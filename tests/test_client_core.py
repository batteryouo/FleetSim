"""Compare the C++ client core with the Python protocol v5 reference."""
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict

import msgpack
import zmq

from assets.doors import DoorCompiler
from env import ProtocolError, World
from env.transport import ZmqTransport
from env.world import WorldProcess, find_godot, load_json

ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT / "sim" / "generated"
DRIVER = "fleetsim_core_run.exe" if os.name == "nt" else "fleetsim_core_run"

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
  def call_driver(self, **scenario):
    source, output = (self.folder / name for name in ("scenario.json", "result.msgpack"))
    source.write_text(json.dumps(scenario, allow_nan=False), encoding="utf-8")
    process = subprocess.run([str(self.driver), str(source), str(output), "--requests"],
      capture_output=True, text=True, timeout=90)
    self.assertEqual(process.returncode, 0, process.stderr)
    return msgpack.unpackb(output.read_bytes(), raw=False)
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
  def run_reference(self, config, operations, godot):
    ids = config["robots"]
    process = WorldProcess(godot)
    transport = Capture(ZmqTransport(process.endpoint))
    with World(transport, process) as world:
      world.configure(load_json(config["map"]), load_json(config["robot_spec"]), ids,
        **{key: config[key] for key in ("physics_dt", "physics_steps_per_control",
                                       "pedestrians", "obstacles") if key in config})
      previous = {}
      expected = []
      for op in operations:
        try:
          if op["type"] == "reset":
            values = [float("nan") if value is None else value for value in op["poses"]]
            poses = robot_vectors(ids, values, 3)
            observation = world.reset(op["seed"], poses, op.get("doors"), op.get("obstacles"))
          else:
            values = robot_vectors(ids, op["actions"], 2)
            actions = {robot: values[robot] for robot in world.active_robots}
            observation = world.step(actions, op.get("doors"))
        except ProtocolError as error:
          expected.append(dict(status=error.code, message=error.message))
        except ValueError:
          expected.append(dict(status="invalid_argument"))
        except RuntimeError:
          expected.append(dict(status="invalid_state"))
        else:
          data = snapshot(observation, ids, previous)
          previous = data["robots"]
          expected.append(dict(status="ok", observation=data))
      requests = list(transport.requests)
    return expected, requests
  def compare(self, config, operations, *, connect=False):
    godot = self.godot()
    if connect:
      process = WorldProcess(godot)
      try:
        actual = self.call_driver(config=config, operations=operations, endpoint=process.endpoint)
        self.assertEqual(process.stop(), 0)
      finally:
        process.stop(0)
    else:
      actual = self.call_driver(config=config, operations=operations, godot=godot)
    self.assertEqual(actual["launch"]["status"], "ok", actual["launch"]["message"])
    self.assertEqual(actual["configure"]["status"], "ok", actual["configure"]["message"])
    expected, requests = self.run_reference(config, operations, godot)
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
        self.assert_same(python["observation"], observation, f"operation {i}")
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
    with zmq.Context() as context, context.socket(zmq.REP) as silent, ThreadPoolExecutor() as pool:
      silent.setsockopt(zmq.RCVTIMEO, 3000)
      port = silent.bind_to_random_port("tcp://127.0.0.1")
      config = self.config(GENERATED / "test_room.json", ["r"])
      run = pool.submit(self.call_driver, config=config, operations=[reset(1, 0, 0, 0)] * 2,
                        endpoint=f"tcp://127.0.0.1:{port}", request_timeout_ms=500)
      self.assertEqual(msgpack.unpackb(silent.recv(), raw=False)["type"], "configure")
      silent.send(msgpack.packb(dict(protocol=5, type="configure", robots=["r"])))
      self.assertEqual(msgpack.unpackb(silent.recv(), raw=False)["type"], "reset")
      result = run.result()
      self.assertEqual(result["launch"]["status"], "ok")
      self.assertEqual(result["configure"]["status"], "ok")
      self.assertEqual([reply["status"] for reply in result["operations"]], ["timeout", "io"])
      self.assertEqual(len(result["requests"]), 2)
