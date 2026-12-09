"""Compare the C++ client core with the Python protocol v5 reference."""
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict

import msgpack
import numpy as np
import zmq

from assets.doors import DoorCompiler
from env import ProtocolError, World, protocol
from env.noise import load_noise
from env.recording import EpisodeRecorder, load_episode
from env.transport import ZmqTransport
from env.world import SIM_DIR, WorldProcess, find_godot, load_json

ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT / "sim" / "generated"
A100_NOISE = ROOT / "spec" / "noise" / "a100.yaml"
DRIVER = "fleetsim_core_run.exe" if os.name == "nt" else "fleetsim_core_run"
ABI_DRIVER = "fleetsim_abi_run.exe" if os.name == "nt" else "fleetsim_abi_run"
LIBRARY = "fleetsim.dll" if os.name == "nt" else "libfleetsim.so.0.1"
BINDING_DRIVER = ROOT / "tests" / "binding_run.py"
DRIVER_KINDS = ("abi", "binding")
SENSED_FIELDS = ("range", "pose_x", "pose_y", "pose_yaw", "velocity_v", "velocity_w")

class Capture:
  def __init__(self, transport):
    self.transport = transport
    self.requests = []
  def request(self, payload):
    self.requests.append(payload)
    return self.transport.request(payload)
  def close(self):
    self.transport.close()

def robot_vectors(robots, flat, width):
  return {key: flat[i * width:(i + 1) * width] for i, key in enumerate(robots)}

def step(*actions, doors=None):
  operation = dict(type="step", actions=list(actions))
  if doors is not None:
    operation["doors"] = doors
  return operation

def reset(seed, *poses, **options):
  return dict(type="reset", seed=seed, poses=list(poses), **options)

def sensed_data(sensed):
  scan = asdict(sensed.scan)
  scan["ranges"] = sensed.scan.ranges.astype("<f8", copy=False).tobytes()
  return dict(scan=scan, pose=list(sensed.odometry.pose), velocity=list(sensed.odometry.velocity))

def snapshot(observation, robots, previous):
  current = {}
  for key in robots:
    if key in observation.robots:
      robot = observation.robots[key]
      entry = asdict(robot)
      entry.pop("sensed")
      entry.pop("terminated")
      entry["scan"]["ranges"] = robot.scan.ranges.astype("<f8", copy=False).tobytes()
      entry.update(active=not robot.terminated, terminated_this_step=robot.terminated)
      if robot.sensed is not None:
        entry["sensed"] = sensed_data(robot.sensed)
      current[key] = entry
    else:
      current[key] = dict(previous[key], terminated_this_step=False)
  data = dict(seed=observation.seed, step=observation.step, time=observation.time,
              robots=current, events=observation.events,
              doors={key: asdict(door) for key, door in observation.doors.items()})
  for entity in ("obstacles", "pedestrians"):
    values = getattr(observation, entity)
    if values is not None:
      data[entity] = {key: asdict(value) for key, value in values.items()}
  return data

class ClientCoreTests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    candidate = Path(os.environ.get("FLEETSIM_CORE_RUN", ROOT / "build" / "client" / DRIVER))
    if not candidate.is_file():
      raise unittest.SkipTest("Build client/ in build/client or set FLEETSIM_CORE_RUN")
    cls.driver = candidate.resolve()
    cls.abi_driver = Path(os.environ.get("FLEETSIM_ABI_RUN", cls.driver.with_name(ABI_DRIVER))).resolve()
    if not cls.abi_driver.is_file():
      raise unittest.SkipTest("Build fleetsim_abi_run or set FLEETSIM_ABI_RUN")
    cls.library = Path(os.environ.get("FLEETSIM_LIBRARY", cls.driver.with_name(LIBRARY))).resolve()
    if not cls.library.is_file():
      raise unittest.SkipTest("Build the fleetsim library or set FLEETSIM_LIBRARY")
  def setUp(self):
    folder = tempfile.TemporaryDirectory(prefix="fleetsim-parity-")
    self.addCleanup(folder.cleanup)
    self.folder = Path(folder.name)
  def godot(self):
    try:
      return find_godot()
    except RuntimeError as error:
      self.skipTest(str(error))
  def config(self, map_file, robots, **options):
    return dict(map=str(map_file), robot_spec=str(GENERATED / "robots" / "a100.json"),
                robots=robots, **options)
  def run_driver(self, *, kind="core", **scenario):
    source, output = (self.folder / f"{kind}-{suffix}" for suffix in ("scenario.json", "result.msgpack"))
    source.write_text(json.dumps(scenario, allow_nan=False), encoding="utf-8")
    environment = None
    if kind == "core":
      cmd = [str(self.driver), str(source), str(output), "--requests"]
    elif kind == "abi":
      cmd = [str(self.abi_driver), str(source), str(output)]
    else:
      cmd = [sys.executable, str(BINDING_DRIVER), str(source), str(output)]
      environment = dict(os.environ, FLEETSIM_LIBRARY=str(self.library))
    process = subprocess.run(cmd, capture_output=True, text=True, timeout=90, env=environment)
    self.assertEqual(process.returncode, 0, f"{kind}: {process.stderr}")
    return msgpack.unpackb(output.read_bytes(), raw=False)
  def assert_drivers(self, core, other, kind, directories=()):
    """Requires a binding driver to match the core driver; a "python: " rejection matches invalid_argument."""
    def normalize(result):
      return {key: [normalize_message(op) for op in value] if key == "operations"
              else normalize_message(value) for key, value in result.items() if key != "requests"}
    def normalize_message(entry):
      message = entry["message"]
      for first, second in directories:
        for path in (first, second):
          message = message.replace(str(path), "<recordings>").replace(path.as_posix(), "<recordings>")
      return dict(entry, message=message)
    def align(expected, actual, location):
      if not actual["message"].startswith("python: "):
        return actual
      self.assertEqual(actual["status"], "invalid_argument", location)
      self.assertEqual(expected["status"], "invalid_argument", f"{location}: {actual['message']}")
      self.assertNotIn("observation", expected, location)
      return expected
    core, other = normalize(core), normalize(other)
    for key in core.keys() & other.keys():
      if key != "operations":
        other[key] = align(core[key], other[key], key)
      elif len(core[key]) == len(other[key]):
        other[key] = [align(left, right, f"operation {i}")
                      for i, (left, right) in enumerate(zip(core[key], other[key]))]
    self.assert_same(core, other, f"{kind} vs core")
  def call_driver(self, **scenario):
    core = self.run_driver(**scenario)
    for kind in DRIVER_KINDS:
      directories = []
      def mirror(options):
        original = Path(options["directory"])
        alternative = self.folder / kind / original.relative_to(self.folder)
        directories.append((original, alternative))
        return dict(options, directory=str(alternative))
      other = scenario.copy()
      if "recorder" in scenario:
        other["recorder"] = mirror(scenario["recorder"])
      if "operations" in scenario:
        other["operations"] = [dict(op, recorder=mirror(op["recorder"])) if op["type"] == "attach_recorder" else op
                               for op in scenario["operations"]]
      self.assert_drivers(core, self.run_driver(kind=kind, **other), kind, directories)
      for first, second in directories:
        self.assert_recordings(first, second)
    return core
  def assert_same(self, expected, actual, location):
    if isinstance(expected, float):
      self.assertIs(type(actual), float, location)
      self.assertEqual(struct.pack(">d", expected), struct.pack(">d", actual), location)
    elif isinstance(expected, dict):
      self.assertEqual(expected.keys(), actual.keys(), location)
      for key, value in expected.items():
        self.assert_same(value, actual[key], f"{location}.{key}")
    elif isinstance(expected, (list, tuple)):
      self.assertEqual(len(expected), len(actual), location)
      for i, (left, right) in enumerate(zip(expected, actual)):
        self.assert_same(left, right, f"{location}[{i}]")
    else:
      self.assertIs(type(actual), type(expected), location)
      self.assertEqual(expected, actual, location)
  def assert_sensed(self, expected, actual, maxima, location):
    reference_scan, actual_scan = expected["scan"], actual["scan"]
    self.assert_same({k: v for k, v in reference_scan.items() if k != "ranges"},
                     {k: v for k, v in actual_scan.items() if k != "ranges"}, location)
    pairs = [(np.frombuffer(reference_scan["ranges"], dtype="<f8"),
              np.frombuffer(actual_scan["ranges"], dtype="<f8"))]
    for channel in ("pose", "velocity"):
      self.assertEqual(len(expected[channel]), len(actual[channel]), location)
      pairs.extend((np.asarray([a]), np.asarray([b])) for a, b in zip(expected[channel], actual[channel]))
    self.assertEqual(len(pairs), len(SENSED_FIELDS), location)
    for field, (a, b) in zip(SENSED_FIELDS, pairs):
      self.assertEqual(a.shape, b.shape, location)
      finite = np.isfinite(a) & np.isfinite(b)
      special = ~finite
      equal = a[special] == b[special]
      if field == "range" and not np.all(equal):
        left, right = a[special][~equal], b[special][~equal]
        one_sided = (np.isfinite(left) & np.isinf(right)) | (np.isinf(left) & np.isfinite(right))
        value = np.where(np.isfinite(left), left, right)
        sign = np.where(np.isinf(left), left, right)
        limit = np.where(sign > 0, reference_scan["range_max"], reference_scan["range_min"])
        self.assertTrue(np.all(one_sided & (np.abs(value - limit) <= 1e-9)), f"{location}.{field}: limits")
        maxima["boundary"] += len(value)
      else:
        self.assertTrue(np.all(equal), f"{location}.{field}: nonfinite values")
      difference = np.abs(a[finite] - b[finite])
      if difference.size:
        maxima[field] = max(maxima[field], float(difference.max()))
      scale = np.maximum(np.maximum(np.abs(a[finite]), np.abs(b[finite])), 1.0)
      self.assertTrue(np.all(difference <= 1e-12 * scale), f"{location}.{field}: {maxima[field]}")
  def run_reference(self, config, operations, godot, recorder_options=None):
    recorder = EpisodeRecorder(**recorder_options) if recorder_options else None
    def configure(world, options):
      noise = options.get("noise")
      if isinstance(noise, str):
        noise = load_noise(noise)
      ids = options["robots"]
      world.configure(load_json(options["map"]), load_json(options["robot_spec"]), ids,
        **{key: options[key] for key in ("physics_dt", "physics_steps_per_control",
                                         "pedestrians", "obstacles") if key in options}, noise=noise)
      return ids
    process = WorldProcess(godot)
    transport = Capture(ZmqTransport(process.endpoint))
    with World(transport, process, recorder) as world:
      ids = configure(world, config)
      previous = {}
      expected = []
      for op in operations:
        try:
          if op["type"] == "reset":
            values = [float("nan") if value is None else value for value in op["poses"]]
            poses = robot_vectors(ids, values, 3)
            observation = world.reset(op["seed"], poses, op.get("doors"), op.get("obstacles"))
          elif op["type"] == "step":
            values = robot_vectors(ids, op["actions"], 2)
            actions = {robot: values[robot] for robot in world.active_robots}
            observation = world.step(actions, op.get("doors"))
          elif op["type"] == "mark":
            recorder.mark(op["label"], op.get("robot"), **op.get("data", {}))
            observation = None
          elif op["type"] == "configure":
            ids = configure(world, op["config"])
            observation = None
          elif op["type"] == "close_recorder":
            recorder.close()
            observation = None
          else:
            raise AssertionError(op["type"])
        except ProtocolError as error:
          expected.append(dict(status=error.code, message=error.message))
        except ValueError:
          expected.append(dict(status="invalid_argument"))
        except RuntimeError:
          expected.append(dict(status="invalid_state"))
        else:
          if observation is None:
            expected.append(dict(status="ok"))
          else:
            data = snapshot(observation, ids, previous)
            previous = data["robots"]
            expected.append(dict(status="ok", observation=data))
      requests = list(transport.requests)
    return expected, requests
  def assert_recordings(self, expected, actual):
    def files(directory):
      return {path.relative_to(directory): path for path in directory.rglob("*") if path.is_file()}
    left, right = files(expected), files(actual)
    self.assertEqual(left.keys(), right.keys())
    for name, path in left.items():
      self.assertEqual(path.read_bytes(), right[name].read_bytes(), str(name))
  def compare(self, config, operations, *, connect=False, record=None, compare_noise=True, maxima=None):
    godot = self.godot()
    args = dict(config=config, operations=operations, godot=godot)
    reference_recorder = None
    if record is not None:
      base = dict(keep="all", include_scans=False) | record
      args["recorder"] = dict(base, directory=str(self.folder / "cpp"))
      reference_recorder = dict(base, directory=str(self.folder / "python"))
    if connect:
      def connected(kind):
        process = WorldProcess(godot)
        try:
          result = self.run_driver(kind=kind, config=config, operations=operations, endpoint=process.endpoint)
          self.assertEqual(process.stop(), 0)
          return result
        finally:
          process.stop(0)
      actual = connected("core")
      for kind in DRIVER_KINDS:
        self.assert_drivers(actual, connected(kind), kind)
    else:
      actual = self.call_driver(**args)
    self.assertEqual(actual["launch"]["status"], "ok", actual["launch"]["message"])
    self.assertEqual(actual["configure"]["status"], "ok", actual["configure"]["message"])
    self.assertEqual(actual["close"]["status"], "ok", actual["close"]["message"])
    if record is not None:
      self.assertEqual(actual["recorder"]["status"], "ok", actual["recorder"]["message"])
      again = self.call_driver(**dict(args, recorder=dict(base, directory=str(self.folder / "repeat"))))
      self.assertEqual(msgpack.packb(actual), msgpack.packb(again), "Two independent C++ runs")
      self.assert_recordings(self.folder / "cpp", self.folder / "repeat")
    expected, requests = self.run_reference(config, operations, godot, reference_recorder)
    if record is not None:
      self.assert_recordings(self.folder / "python", self.folder / "cpp")
    self.assertEqual(len(requests), len(actual["requests"]))
    for i, (python, cpp) in enumerate(zip(requests, actual["requests"])):
      self.assertEqual(python, cpp, f"request {i}")
    self.assertEqual(len(expected), len(actual["operations"]))
    for i, (python, cpp) in enumerate(zip(expected, actual["operations"])):
      self.assertEqual(python["status"], cpp["status"], f"operation {i}: {cpp['message']}")
      if "message" in python:
        self.assertEqual(python["message"], cpp["message"])
      if "observation" in python:
        observation = cpp["observation"]
        self.assertEqual(list(observation["robots"]), config["robots"])
        reference = python["observation"]
        self.assertEqual(reference.keys(), observation.keys())
        for key in reference.keys() - {"robots"}:
          self.assert_same(reference[key], observation[key], f"operation {i}.{key}")
        for robot_id, robot in reference["robots"].items():
          actual_robot = observation["robots"][robot_id]
          location = f"operation {i}.{robot_id}"
          self.assertEqual("sensed" in robot, "sensed" in actual_robot, location)
          self.assert_same({k: v for k, v in robot.items() if k != "sensed"},
                           {k: v for k, v in actual_robot.items() if k != "sensed"}, location)
          if compare_noise and "sensed" in robot:
            self.assert_sensed(robot["sensed"], actual_robot["sensed"], maxima, location)
    return actual["operations"]
  def ward_with_motion(self):
    ward = load_json(GENERATED / "synthetic_ward.json")
    door = next(a for a in ward["annotations"] if a["id"] == "north1_door")
    door["motion"] = DoorCompiler().compile(door, dict(kind="single_swing",
      leaves=[dict(hinge=[5.42, 2.0], width=1.16, closed_yaw=0.0, swing=1)]))
    path = self.folder / "ward.json"
    path.write_text(json.dumps(ward), encoding="utf-8")
    return path
  def test_room_requests_and_observations(self):
    config = self.config(GENERATED / "test_room.json", ["r"])
    operations = [reset(7, 0, 0, -0.0)]
    operations.extend(step(0.45, 0.11 if i < 25 else -0.11) for i in range(50))
    observations = self.compare(config, operations, connect=True)
    self.assertTrue(all(item["status"] == "ok" for item in observations))
  def test_ward_door_commands_and_terminated_robot(self):
    door = "north1_door"
    config = self.config(self.ward_with_motion(), ["z", "a"], physics_dt=1e-2,
                         physics_steps_per_control=10)
    operations = [reset(9, 6, 0.8, math.pi / 2, 3, 0, 0, doors={door: "closed"})]
    operations += [step(0, 0, 0, 0, doors={door: "open"})] + [step(0, 0, 0, 0)] * 12
    operations += [step(0, 0, 0, 0, doors={door: "close"})] + [step(0, 0, 0, 0)] * 12
    operations += [step(1, 0, 0, 0)] * 36
    observations = [item["observation"] for item in self.compare(config, operations)]
    self.assertTrue(any(item["doors"][door]["state"] == "open" for item in observations))
    self.assertEqual(observations[-1]["doors"][door]["state"], "closed")
    collision, = [item for item in observations if item["robots"]["z"]["terminated_this_step"]]
    self.assertEqual([(event["with"], event["other"]) for event in collision["events"]], [("door", door)])
    self.assertFalse(observations[-1]["robots"]["z"]["active"])
  def test_pedestrians_and_obstacles(self):
    pedestrians = dict(count=2, spawn_regions=["spawn"], goals=["north0", "utility"], observe=True)
    obstacles = dict(catalog={"crate": dict(lidar_transparent=False, parts=[
      dict(center=[0, 0], size=[0.3, 0.3], yaw=0, z_min=0, z_max=0.5, estimated=True)])},
      placements=[dict(type="crate", count=1, regions=["spawn"])], observe=True)
    config = self.config(GENERATED / "synthetic_ward.json", ["r"],
                         pedestrians=pedestrians, obstacles=obstacles)
    operations = [reset(11, 1, 0, 0, obstacles={"crate_0": [9, -0.3, 0]})] + [step(0, 0)] * 15
    observations = [item["observation"] for item in self.compare(config, operations)]
    self.assertEqual(list(observations[0]["obstacles"]), ["crate_0"])
    self.assertNotIn("obstacles", observations[1])
    self.assertEqual(len(observations[-1]["pedestrians"]), 2)
  def test_rejections_do_not_advance_episode(self):
    config = self.config(GENERATED / "test_room.json", ["r"])
    operations = [step(0, 0), reset(1, 0, 0), reset(1, 0, None, 0), reset(1, 0, 0, 0),
                  step(0.1, 0), step(0, 0, doors={"missing": "close"}), step(0.1, 0)]
    result = self.compare(config, operations)
    self.assertEqual([item["status"] for item in result], [
      "invalid_state", "invalid_argument", "invalid_argument", "ok", "ok", "invalid_argument", "ok"])
    self.assertEqual(result[-1]["observation"]["step"], 2)
  def test_duplicate_door_commands_are_rejected(self):
    door = "north1_door"
    config = self.config(self.ward_with_motion(), ["r"])
    operations = [reset(3, 3, 0, 0), step(0, 0, doors=[[door, "open"], [door, "close"]]),
                  step(0, 0, doors=[[door, "open"]])]
    result = self.call_driver(config=config, operations=operations, godot=self.godot())
    self.assertEqual([item["status"] for item in result["operations"]],
                     ["ok", "invalid_argument", "ok"])
    self.assertIn(door, result["operations"][1]["message"])
    self.assertEqual(result["operations"][2]["observation"]["step"], 1)
    self.assertEqual(len(result["requests"]), 3)
  def test_bogus_executable_reports_process_error(self):
    result = self.call_driver(godot="missing-godot", startup_timeout_ms=200)
    self.assertEqual(result["launch"]["status"], "process")
    self.assertIn("not found", result["launch"]["message"])
  def test_transport_timeout_closes_the_socket(self):
    def with_silent_server(kind):
      with zmq.Context() as context, context.socket(zmq.REP) as silent, ThreadPoolExecutor() as pool:
        silent.setsockopt(zmq.RCVTIMEO, 3000)
        port = silent.bind_to_random_port("tcp://127.0.0.1")
        config = self.config(GENERATED / "test_room.json", ["r"])
        run = pool.submit(self.run_driver, kind=kind, config=config, operations=[reset(1, 0, 0, 0)] * 2,
                          endpoint=f"tcp://127.0.0.1:{port}", request_timeout_ms=500)
        self.assertEqual(msgpack.unpackb(silent.recv(), raw=False)["type"], "configure")
        silent.send(msgpack.packb(dict(protocol=5, type="configure", robots=["r"])))
        self.assertEqual(msgpack.unpackb(silent.recv(), raw=False)["type"], "reset")
        return run.result()
    result = with_silent_server("core")
    for kind in DRIVER_KINDS:
      self.assert_drivers(result, with_silent_server(kind), kind)
    self.assertEqual(result["launch"]["status"], "ok")
    self.assertEqual(result["configure"]["status"], "ok")
    self.assertEqual([reply["status"] for reply in result["operations"]], ["timeout", "io"])
    self.assertEqual(len(result["requests"]), 2)
  def test_a100_yaml_noise_recording_is_exact(self):
    door = "north1_door"
    config = self.config(self.ward_with_motion(), ["z", "a"], noise=str(A100_NOISE))
    operations = [reset(9, 6, 0.8, math.pi / 2, 3, 0, 0, doors={door: "closed"})]
    for i in range(50):
      command = {door: "open"} if i == 0 else {door: "close"} if i == 24 else None
      operations.append(step(0.0, 0.0, 0.15, -0.04, doors=command))
    result = self.compare(config, operations, record={}, compare_noise=False)
    self.assertTrue(all(item["status"] == "ok" for item in result))
    states = [item["observation"]["doors"][door]["state"] for item in result]
    self.assertIn("open", states)
    self.assertEqual(states[-1], "closed")
    episode = load_episode(self.folder / "cpp" / "episodes" / "000001.msgpack")
    self.assertEqual(episode.config["noise"], load_noise(A100_NOISE))
    self.assertIn("scan", episode.frames[0]["robots"]["z"])
    self.assertNotIn("sensed", episode.frames[0]["robots"]["z"])
  def test_noisy_collision_recording_and_replay(self):
    noise = load_noise(A100_NOISE)
    noise["lidar"].update(range_stddev=0.12, range_stddev_per_meter=0.015,
                         resolution=0.0, dropout_probability=0.08)
    noise["odometry"].update(translation_stddev_per_radian=0.01, rotation_stddev_per_meter=0.01)
    config = self.config(self.ward_with_motion(), ["z", "a"], noise=noise)
    door = "north1_door"
    operations = [reset(2026, 6, 0.8, math.pi / 2, 3, 0, 0, doors={door: "closed"})]
    operations += [step(1.0, 0.0, 0.22, 0.13)] * 36
    maxima = dict.fromkeys((*SENSED_FIELDS, "boundary"), 0)
    result = self.compare(config, operations, record={}, maxima=maxima)
    observations = [op["observation"] for op in result]
    collision, = [observation for observation in observations
                  if observation["robots"]["z"]["terminated_this_step"]]
    self.assertEqual(collision["events"][0]["other"], door)
    self.assertFalse(observations[-1]["robots"]["z"]["active"])
    self.assert_same(collision["robots"]["z"]["sensed"], observations[-1]["robots"]["z"]["sensed"],
                     "Retained sensed values after termination")
    path = self.folder / "cpp" / "episodes" / "000001.msgpack"
    replay_maxima = dict.fromkeys((*SENSED_FIELDS, "boundary"), 0)
    for i, (recorded, actual) in enumerate(zip(load_episode(path).sensed(), observations, strict=True)):
      for robot, sensed in recorded.items():
        self.assert_sensed(sensed_data(sensed), actual["robots"][robot]["sensed"], replay_maxima,
                           f"recorded frame {i}.{robot}")
    resimulation = subprocess.run([sys.executable, "-m", "tools.resimulate", str(path),
                                   "--godot", self.godot()], capture_output=True, text=True, timeout=90)
    self.assertEqual(resimulation.returncode, 0, resimulation.stdout + resimulation.stderr)
    self.assertEqual(resimulation.stdout.strip(), "identical")
    check = self.folder / "replay-check.json"
    replay = subprocess.run([self.godot(), "--headless", "--path", str(SIM_DIR), "--script",
      "res://viewer/replay.gd", "--", "--episode", str(path), "--time", "1.0", "--check", str(check)],
      capture_output=True, text=True, timeout=90)
    self.assertEqual(replay.returncode, 0, replay.stdout + replay.stderr)
    self.assertTrue(load_json(check))
    print(f"\nSensed maxima against env: {maxima}\nSensed maxima from recorded episode: {replay_maxima}")
  def test_recording_masks_world_ground_truth(self):
    pedestrians = dict(count=2, spawn_regions=["spawn"], goals=["north0", "utility"])
    obstacles = dict(catalog={"crate": dict(lidar_transparent=False, parts=[
      dict(center=[0, 0], size=[0.3, 0.3], yaw=0, z_min=0, z_max=0.5, estimated=True)])},
      placements=[dict(type="crate", count=1, regions=["spawn"])], observe=False)
    config = self.config(GENERATED / "synthetic_ward.json", ["r"],
                         pedestrians=pedestrians, obstacles=obstacles)
    operations = [reset(11, 1, 0, 0, obstacles={"crate_0": [9, -0.3, 0]})] + [step(0, 0)] * 8
    result = self.compare(config, operations, record=dict(include_scans=True))
    plain, _ = self.run_reference(config, operations, self.godot())
    self.assert_same([op["observation"] for op in plain], [op["observation"] for op in result],
                     "Recorder transparency")
    episode = load_episode(self.folder / "cpp" / "episodes" / "000001.msgpack")
    self.assertEqual(len(episode.frames[0]["pedestrians"]), 2)
    self.assertIn("crate_0", episode.frames[0]["obstacles"])
    self.assertNotIn("observe", episode.config["pedestrians"])
    self.assertIs(episode.config["obstacles"]["observe"], False)
  def test_incident_recording_numbering_and_mark(self):
    config = self.config(GENERATED / "test_room.json", ["r"])
    mark = dict(type="mark", label="D\u00e9tour \U0001f680", robot="r",
                data=dict(nested=[{"values": [1e-5, 1e16, -0.0, True, {}, []]}], note="line\n\u00e9"))
    operations = [reset(1, 0, 0, 0), step(0, 0), reset(2, 0, 0, 0), step(0, 0), mark,
                  dict(type="configure", config=config)]
    result = self.compare(config, operations, record=dict(keep="incidents"))
    self.assertTrue(all(item["status"] == "ok" for item in result))
    folder = self.folder / "cpp" / "episodes"
    self.assertEqual(sorted(p.name for p in folder.iterdir()), ["000002.json", "000002.msgpack"])
    self.compare(config, [reset(3, 0, 0, 0), mark, dict(type="close_recorder"), step(0, 0)],
                 record=dict(keep="incidents"))
    self.assertEqual(sorted(p.name for p in folder.iterdir()),
                     ["000002.json", "000002.msgpack", "000003.json", "000003.msgpack"])
    row, = load_episode(folder / "000003.msgpack").index["events"]
    self.assertEqual(row["detail"]["label"], mark["label"])
  def test_null_noise_means_no_noise(self):
    config = self.config(GENERATED / "test_room.json", ["r"], noise=None)
    operations = [reset(5, 0, 0, 0)] + [step(0.3, 0.1)] * 5
    result = self.compare(config, operations, record={})
    self.assertTrue(all(item["status"] == "ok" for item in result))
    self.assertNotIn("sensed", result[-1]["observation"]["robots"]["r"])
  def test_invalid_noise_preserves_episode(self):
    config = self.config(GENERATED / "test_room.json", ["r"])
    bad = dict(config, noise={"version": 1})
    result = self.call_driver(config=config, godot=self.godot(), operations=[
      reset(1, 0, 0, 0), step(0, 0), dict(type="configure", config=bad), step(0, 0)])
    self.assertEqual([op["status"] for op in result["operations"]],
                     ["ok", "ok", "invalid_argument", "ok"])
    self.assertEqual(result["operations"][-1]["observation"]["step"], 2)
    self.assertEqual([protocol.decode(request)["type"] for request in result["requests"]],
                     ["configure", "reset", "step", "step"])
  def test_late_attachment_and_recorder_io_error_leave_world_usable(self):
    config = self.config(GENERATED / "test_room.json", ["r"])
    spec = load_json(config["robot_spec"])
    original = protocol.request("configure", map=load_json(config["map"]),
      robot_specs={spec["id"]: spec}, robots=[{"id": "r", "spec": spec["id"]}],
      physics_dt=0.01, physics_steps_per_control=10, noise=None)
    digest = hashlib.sha256(protocol.encode(original)).hexdigest()[:16]
    directory = self.folder / "blocked"
    for base in (directory, *(self.folder / kind / "blocked" for kind in DRIVER_KINDS)):
      (base / "configs" / f"{digest}.msgpack").mkdir(parents=True)
    result = self.call_driver(config=config, godot=self.godot(), operations=[
      reset(1, 0, 0, 0), dict(type="attach_recorder", recorder={"directory": str(directory)}),
      reset(2, 0, 0, 0), step(0, 0), dict(type="configure", config=config),
      reset(3, 0, 0, 0), step(0, 0), dict(type="recorder_status"),
      dict(type="mark", label="failed"), dict(type="close_recorder")])
    ops = result["operations"]
    self.assertEqual([op["status"] for op in ops],
                     ["ok", "ok", "invalid_state", "ok", "ok", "ok", "ok", "io", "io", "io"])
    self.assertEqual(ops[3]["observation"]["seed"], 1)
    self.assertEqual(ops[6]["observation"]["seed"], 3)
    self.assertEqual(ops[6]["observation"]["step"], 1)
    self.assertEqual(ops[7], ops[8])
    self.assertEqual(ops[7], ops[9])
    self.assertEqual(ops[7], result["close"])
