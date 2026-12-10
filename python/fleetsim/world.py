"""A FleetSim World reached through the library."""
import ctypes as C
import json
import math
import os
import weakref
from collections.abc import Mapping

import numpy as np

from fleetsim._library import (DOOR_CLOSE, DOOR_OPEN, TARGET_DOOR, Command, Error, LaunchOptions, ResetOptions,
                               add_note, check, lib, text)
from fleetsim.config import Config
from fleetsim.maps import Map
from fleetsim.observation import Observation
from fleetsim.recording import Recorder

_DOOR_COMMANDS = {"open": DOOR_OPEN, "close": DOOR_CLOSE}
_EMPTY = (C.c_double * 1)()
_DOUBLES = C.POINTER(C.c_double)

def _milliseconds(seconds: float, label: str) -> int:
  if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not math.isfinite(seconds):
    raise ValueError(f"{label} must be a finite number of seconds")
  value = round(seconds * 1000)
  if not 1 <= value <= 2 ** 32 - 1:
    raise ValueError(f"{label} must be between 0.001 and {(2 ** 32 - 1) / 1000} seconds")
  return value

def _rows(values, width: int, label: str, robots: tuple, optional=frozenset()) -> np.ndarray:
  if isinstance(values, Mapping):
    unknown = [key for key in values if key not in robots]
    if unknown:
      raise ValueError(f"Unknown robot IDs {unknown}; configured robots are {list(robots)}")
    missing = [robot for robot in robots if robot not in values and robot not in optional]
    if missing:
      raise ValueError(f"Missing {label} for {missing}")
    values = [values.get(robot, (0.0,) * width) for robot in robots]
  rows = np.array(values, dtype=np.float64)
  if rows.size == 0:
    rows = rows.reshape(0, width)
  if rows.ndim != 2 or rows.shape[1] != width:
    raise ValueError(f"Expected {width} values per {label}")
  # Before the first configure the library reports the missing configuration itself.
  if robots and len(rows) != len(robots):
    raise ValueError(f"Expected one {label} for each of the {len(robots)} configured robots, got {len(rows)}")
  return np.ascontiguousarray(rows)

def _pointer(rows: np.ndarray):
  return rows.ctypes.data_as(_DOUBLES) if rows.size else C.cast(_EMPTY, _DOUBLES)

def _layout(value, label: str, convert) -> bytes | None:
  if value is None:
    return None
  if not isinstance(value, Mapping):
    raise TypeError(f"{label} must be a dict keyed by ID")
  return json.dumps({str(key): convert(item) for key, item in value.items()}, allow_nan=False).encode("utf-8")

def _plain(value):
  # Values pass through unchanged, as in env/, so integers stay integers in the request and the recording.
  return value.item() if isinstance(value, np.generic) else value

def _door_state(value) -> str:
  if value not in ("open", "closed"):
    raise ValueError(f"Initial door state must be 'open' or 'closed', not {value!r}")
  return value

def _pose(value) -> list:
  return [_plain(item) for item in value]

class World:
  """One World behind the library. Not thread-safe; Worlds on different threads run in parallel.

  Poses are (x, y, yaw) and actions (v, w) in metres, radians and seconds. Each reset and step returns a new
  Observation; earlier observations and their arrays stay valid and unchanged.
  """
  def __init__(self, handle: int):
    self._handle = handle
    self._finalizer = weakref.finalize(self, lib.fsim_world_free, handle)
    self._robots = ()
    self._terminated = frozenset()
    self._closed = False
  @classmethod
  def launch(cls, godot: str | None = None, sim: str | None = None, bind: str | None = None,
             startup_timeout: float = 60.0, request_timeout: float = 60.0, stop_timeout: float = 10.0,
             log: str | os.PathLike | None = None) -> "World":
    """Starts a local World. Godot comes from `godot`, then GODOT_BIN, then PATH; the project from `sim`,
    then FLEETSIM_SIM_DIR, then the checkout the library was built from. The World's output goes to `log`,
    which is kept, or to a temporary file removed with the World."""
    options = LaunchOptions(C.sizeof(LaunchOptions), text(godot), text(sim), text(bind),
                            _milliseconds(startup_timeout, "startup_timeout"),
                            _milliseconds(request_timeout, "request_timeout"),
                            _milliseconds(stop_timeout, "stop_timeout"), text(log))
    handle = C.c_void_p()
    check(lib.fsim_world_launch(C.byref(options), C.byref(handle)))
    return cls(handle.value)
  @classmethod
  def connect(cls, endpoint: str, request_timeout: float = 60.0) -> "World":
    """Connects to a running World, for example "tcp://127.0.0.1:5555". A request timeout closes the
    connection; later calls then raise an io Error."""
    handle = C.c_void_p()
    check(lib.fsim_world_connect(text(endpoint), _milliseconds(request_timeout, "request_timeout"),
                                 C.byref(handle)))
    return cls(handle.value)
  @property
  def robots(self) -> tuple:
    """Configured robot IDs in configured order."""
    return self._robots
  def configure(self, config: Config | Mapping | str) -> None:
    """Configures the scene; a rejected configuration leaves the World unchanged."""
    if not isinstance(config, Config):
      config = Config(config)
    data = config.text.encode("utf-8")
    check(lib.fsim_world_configure(self._handle, data, len(data)))
    self._robots = tuple(str(robot) for robot in json.loads(data).get("robots", []))
    self._terminated = frozenset()
  def attach_recorder(self, recorder: Recorder) -> None:
    """Records every later episode; attach before configure."""
    check(lib.fsim_world_attach_recorder(self._handle, recorder._handle))
  def map(self) -> Map:
    """The map of the last successful configure; raises an invalid_state Error before the first one."""
    handle = C.c_void_p()
    check(lib.fsim_world_map(self._handle, C.byref(handle)))
    return Map(handle.value)
  def reset(self, seed: int, poses, doors: Mapping | None = None, obstacles: Mapping | None = None) -> Observation:
    """Starts an episode. `poses` covers every configured robot, as a sequence in configured order, an
    (n, 3) array or a dict keyed by robot ID. `doors` maps door IDs to "open" or "closed"; `obstacles` maps
    obstacle IDs to (x, y, yaw)."""
    if isinstance(seed, bool) or not isinstance(seed, (int, np.integer)) or not 0 <= seed < 2 ** 64:
      raise ValueError("seed must be an integer in [0, 2**64)")
    rows = _rows(poses, 3, "pose", self._robots)
    options = ResetOptions(C.sizeof(ResetOptions), _layout(doors, "doors", _door_state),
                           _layout(obstacles, "obstacles", _pose))
    output = C.c_void_p()
    check(lib.fsim_world_reset(self._handle, int(seed), _pointer(rows), len(rows), C.byref(options),
                               C.byref(output)))
    return self._observed(output.value)
  def step(self, actions, doors: Mapping | None = None) -> Observation:
    """Advances one control period. `actions` holds (v, w) per configured robot, as a sequence, an (n, 2)
    array or a dict that may leave out terminated robots. `doors` maps door IDs to "open" or "close"."""
    rows = _rows(actions, 2, "action", self._robots, self._terminated)
    names, items = [], []
    if doors is not None:
      if not isinstance(doors, Mapping):
        raise TypeError("doors must be a dict keyed by door ID")
      for door, command in doors.items():
        if command not in _DOOR_COMMANDS:
          raise ValueError(f"Door command for {door} must be 'open' or 'close'")
        names.append(text(door))
        items.append(Command(C.sizeof(Command), TARGET_DOOR, names[-1], _DOOR_COMMANDS[command], None))
    commands = (Command * len(items))(*items) if items else None
    output = C.c_void_p()
    check(lib.fsim_world_step(self._handle, _pointer(rows), len(rows), commands, len(items), C.byref(output)))
    return self._observed(output.value)
  def close(self) -> None:
    """Asks the World to exit, stops a launched process and ends the recorded episode. Raises the first
    recording failure, or an io Error after a lost connection. Closing again does nothing."""
    if self._closed:
      return
    self._closed = True
    check(lib.fsim_world_close(self._handle))
  def __enter__(self) -> "World":
    return self
  def __exit__(self, kind, error, traceback) -> None:
    try:
      self.close()
    except Error as failure:
      if error is None:
        raise
      add_note(error, f"Closing the World also failed: {failure}")
  def _observed(self, handle: int) -> Observation:
    observation = Observation(handle)
    self._terminated = frozenset(robot.id for robot in observation.robots if not robot.active)
    return observation
