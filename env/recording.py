"""Episode recording, incident index and reader; see docs/recording.md."""
import copy
from dataclasses import dataclass
from functools import cached_property
import hashlib
import json
from pathlib import Path

import msgpack

from env import protocol
from env.noise import NoiseModel

FORMAT = "fleetsim-episode"
FORMAT_VERSION = 3
INCIDENT_KINDS = ("collision", "termination", "door_blocked", "mark")
KEEP_MODES = ("all", "incidents")

def _hidden_observations(message: dict) -> tuple:
  if message.get("type") != "configure":
    return ()
  return tuple(name for name in ("pedestrians", "obstacles")
               if isinstance(options := message.get(name), dict) and options.get("observe", False) is False)

def observed_configure(message: dict) -> dict:
  """Enables ground truth for recording and leaves invalid options for the World to reject."""
  hidden = _hidden_observations(message)
  if not hidden:
    return message
  return {**message, **{name: {**message[name], "observe": True} for name in hidden}}
def frame_from_reply(reply: dict, include_scans: bool = False) -> dict:
  """Converts a decoded reset or step reply into a recorded frame without request fields."""
  robots = {}
  for robot_id, data in reply["robots"].items():
    robot = {"pose": data["pose"], "velocity": data["velocity"], "terminated": data["terminated"]}
    if include_scans:
      robot["scan"] = data["scan"]
    robots[robot_id] = robot
  frame = {"step": reply["step"], "time": reply["time"], "robots": robots}
  if "pedestrians" in reply:
    frame["pedestrians"] = reply["pedestrians"]
  if "obstacles" in reply:
    frame["obstacles"] = reply["obstacles"]
  frame["doors"] = reply.get("doors", {})
  frame["events"] = reply["events"]
  return frame

def _collision(event) -> bool:
  # Only complete collision events are indexed; other events stay in their frame unchanged.
  time = event.get("time") if isinstance(event, dict) else None
  return (isinstance(event, dict) and event.get("type") == "collision"
          and all(isinstance(event.get(key), str) for key in ("robot", "with", "other"))
          and isinstance(time, (int, float)) and not isinstance(time, bool))

class _Indexer:
  def __init__(self, header: dict):
    self.header = header
    self.events = []
    self.terminated = []
    self.blocked = {}
    self.last = None
    self.pedestrians = 0
  def add(self, frame: dict) -> None:
    step, time = frame["step"], frame["time"]
    if self.last is None:
      self.pedestrians = len(frame.get("pedestrians", {}))
    self.last = frame
    for event in filter(_collision, frame["events"]):
      self.events.append({"kind": "collision", "step": step, "time": event["time"], "robot": event["robot"],
        "detail": {"with": event["with"], "other": event["other"]}})
    for robot_id, robot in frame["robots"].items():
      if robot["terminated"] and robot_id not in self.terminated:
        self.terminated.append(robot_id)
        self.events.append({"kind": "termination", "step": step, "time": time, "robot": robot_id, "detail": {}})
    for door_id, door in frame["doors"].items():
      if door["blocked"] != self.blocked.get(door_id, False):
        kind = "door_blocked" if door["blocked"] else "door_unblocked"
        self.events.append({"kind": kind, "step": step, "time": time, "robot": None, "detail": {"door": door_id}})
      self.blocked[door_id] = door["blocked"]
    for mark in frame.get("marks", []):
      self.events.append({"kind": "mark", "step": step, "time": time, "robot": mark.get("robot"),
        "detail": {"label": mark["label"], "data": mark.get("data", {})}})
  def result(self, frames_bytes: int) -> dict:
    events = sorted(self.events, key=lambda event: (event["step"], event["time"]))
    return {"format_version": self.header["format_version"], "config": self.header["config"], "seed": self.header["seed"],
      "steps": self.last["step"], "duration_s": self.last["time"], "robots": list(self.header["poses"]),
      "terminated": self.terminated, "pedestrians": self.pedestrians, "events": events,
      "frames_bytes": frames_bytes}

def has_incident(index: dict) -> bool:
  return any(event["kind"] in INCIDENT_KINDS for event in index["events"])

class EpisodeRecorder:
  """Writes one episode per World reset under `directory`.

  Attach it with `World(transport, recorder=...)` or `World.launch(recorder=...)`. Each configure
  request is stored once under `configs/`; each episode is `episodes/NNNNNN.msgpack` (a header
  followed by one frame per reset or step) plus `episodes/NNNNNN.json` (its incident index), written
  when the episode ends at the next reset or configure, `World.close()`, or `close()`. With
  `keep="incidents"` an episode without collision, termination, door_blocked or mark events is
  deleted when it ends. Ground-truth scans are stored for episodes with client-side sensor noise.
  """
  def __init__(self, directory, keep: str = "all", include_scans: bool = False):
    if keep not in KEEP_MODES:
      raise ValueError(f"keep must be one of {KEEP_MODES}")
    self.directory = Path(directory)
    self.keep = keep
    self.include_scans = include_scans
    (self.directory / "configs").mkdir(parents=True, exist_ok=True)
    (self.directory / "episodes").mkdir(parents=True, exist_ok=True)
    numbers = [int(path.stem) for path in (self.directory / "episodes").glob("*.msgpack") if path.stem.isdigit()]
    self._next = max(numbers, default=0) + 1
    self._config = None
    self._masked = ()
    self._record_scans = include_scans
    self._file = None
    self._path = None
    self._pending = None
    self._indexer = None
    self._doors = {}
    self.last_index = None
  def outgoing(self, message: dict) -> dict:
    """Returns the message to send in place of `message`."""
    return observed_configure(message)
  def incoming(self, message: dict, reply: dict, *, noise: dict | None = None) -> dict:
    """Records a successful reply to `message` and returns the reply the caller should see."""
    kind = reply["type"]
    if kind == "configure":
      self.close()
      payload = protocol.encode({**message, "noise": noise})
      self._config = hashlib.sha256(payload).hexdigest()[:16]
      path = self.directory / "configs" / f"{self._config}.msgpack"
      if not path.exists():
        path.write_bytes(payload)
      self._masked = _hidden_observations(message)
      self._record_scans = self.include_scans or noise is not None
    elif kind == "reset":
      self.close()
      self._start(message)
      self._add(frame_from_reply(reply, self._record_scans))
    elif kind == "step" and self._file is not None:
      frame = frame_from_reply(reply, self._record_scans)
      frame["actions"] = message["actions"]
      if "doors" in message:
        frame["door_commands"] = message["doors"]
      self._add(frame)
    elif kind == "close":
      self.close()
    if any(name in reply for name in self._masked):
      reply = {key: value for key, value in reply.items() if key not in self._masked}
    return reply
  def mark(self, label: str, robot: str | None = None, **data) -> None:
    """Annotates the latest frame with a user incident; `data` must be MessagePack-serialisable."""
    if self._pending is None:
      raise RuntimeError("No episode is being recorded")
    mark = {"label": label, "data": data}
    if robot is not None:
      mark["robot"] = robot
    self._pending["marks"].append(mark)
  def close(self) -> Path | None:
    """Ends the current episode, if any; returns its index path, or None when nothing was kept."""
    if self._file is None:
      return None
    self._flush()
    self._file.close()
    self._file = None
    index = self._indexer.result(self._path.stat().st_size)
    index_path = self._path.with_suffix(".json")
    self.last_index = index
    if self.keep == "incidents" and not has_incident(index):
      self._path.unlink()
      return None
    index_path.write_text(json.dumps(index, indent=2) + "\n", encoding="utf-8")
    return index_path
  def _start(self, message: dict) -> None:
    if self._config is None:
      raise RuntimeError("The recorder was attached after configure; configure the World again")
    self._path = self.directory / "episodes" / f"{self._next:06d}.msgpack"
    self._next += 1
    header = {"format": FORMAT, "format_version": FORMAT_VERSION, "protocol": protocol.PROTOCOL_VERSION,
      "config": self._config, "seed": message["seed"], "poses": copy.deepcopy(message["poses"])}
    if "doors" in message:
      header["doors"] = copy.deepcopy(message["doors"])
    if "obstacles" in message:
      header["obstacles"] = copy.deepcopy(message["obstacles"])
    self._doors = {}
    self._file = self._path.open("wb")
    self._file.write(protocol.encode(header))
    self._indexer = _Indexer(header)
  def _add(self, frame: dict) -> None:
    # The frame is written on the next reply, so detach it from objects the caller may reuse.
    frame = copy.deepcopy(frame)
    self._flush()
    current = frame["doors"]
    frame["doors"] = {key: value for key, value in current.items() if self._doors.get(key) != value}
    self._doors = current
    frame["marks"] = []
    self._pending = frame
  def _flush(self) -> None:
    if self._pending is not None:
      self._file.write(protocol.encode(self._pending))
      self._indexer.add(self._pending)
      self._pending = None

@dataclass
class Episode:
  """A recorded episode: `header`, `frames` in step order, and its incident `index`."""
  path: Path
  header: dict
  frames: list
  index: dict
  @cached_property
  def config(self) -> dict:
    """The recorded configure request and any client-side noise settings."""
    path = self.path.parent.parent / "configs" / f"{self.header['config']}.msgpack"
    return msgpack.unpackb(path.read_bytes(), raw=False)
  def sensed(self):
    """Yields {robot ID: SensedObservation} per frame, or empty maps when noise is off."""
    config = self.config
    noise = config.get("noise")
    if noise is None:
      for _ in self.frames:
        yield {}
      return
    model = NoiseModel(noise, config["physics_dt"] * config["physics_steps_per_control"])
    for frame in self.frames:
      if any("scan" not in robot for robot in frame["robots"].values()):
        raise ValueError("Recomputing sensed observations requires recorded ground-truth scans")
      observation = protocol.observation({**frame, "seed": self.header["seed"]})
      yield model.reset(observation) if observation.step == 0 else model.step(observation)

def load_episode(path) -> Episode:
  """Reads an episode, ignoring a truncated final frame and rebuilding a missing or stale index.

  Every returned frame holds the state of all doors, although files store only changed doors."""
  path = Path(path)
  with path.open("rb") as file:
    objects = iter(msgpack.Unpacker(file, raw=False, strict_map_key=True))
    header = next(objects, None)
    if not isinstance(header, dict) or header.get("format") != FORMAT:
      raise ValueError(f"{path} is not a {FORMAT} file")
    if header.get("format_version") not in (1, 2, FORMAT_VERSION):
      raise ValueError(f"{path} has unsupported format version {header.get('format_version')}")
    frames = list(objects)
  if not frames:
    raise ValueError(f"{path} has no complete frame")
  doors = {}
  for frame in frames:
    doors = {**doors, **frame["doors"]}
    frame["doors"] = doors
  index_path = path.with_suffix(".json")
  size = path.stat().st_size
  index = json.loads(index_path.read_text(encoding="utf-8")) if index_path.exists() else None
  if index is None or index.get("frames_bytes") != size:
    indexer = _Indexer(header)
    for frame in frames:
      indexer.add(frame)
    index = indexer.result(size)
  return Episode(path, header, frames, index)

def list_episodes(directory, kinds=None) -> list:
  """Returns episode indexes under `directory`, each with a `path`, optionally only those
  containing at least one event of the given kinds."""
  result = []
  for path in sorted((Path(directory) / "episodes").glob("*.msgpack")):
    index_path = path.with_suffix(".json")
    index = json.loads(index_path.read_text(encoding="utf-8")) if index_path.exists() else None
    if index is None or index.get("frames_bytes") != path.stat().st_size:
      index = load_episode(path).index
    if kinds is None or any(event["kind"] in kinds for event in index["events"]):
      result.append({**index, "path": path})
  return result
