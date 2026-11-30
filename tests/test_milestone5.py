import json
import math
import subprocess
import tempfile
import unittest

import numpy as np

from assets.build import ROOT
from env import protocol
from env.protocol import ProtocolError
from env.transport import ZmqTransport
from env.world import World, WorldProcess, find_godot
from tools.m3_fixtures import compiled, robot_spec, wall

TOLERANCE = 1e-6

FAST = {"min_linear_velocity": -40.0, "max_linear_velocity": 40.0, "min_angular_velocity": -40.0,
        "max_angular_velocity": 40.0, "max_linear_acceleration": 1e6, "max_angular_acceleration": 1e6}

class Recording:
  def __init__(self, transport):
    self.transport = transport
    self.replies = []
  def request(self, payload):
    reply = self.transport.request(payload)
    self.replies.append(reply)
    return reply
  def close(self):
    self.transport.close()

class Milestone5Tests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    find_godot()
    cls.spec = robot_spec()
    cls.fast = {**cls.spec, **FAST}
    cls.radius = cls.spec["footprint"]["radius"]
    cls.offset = cls.spec["footprint"]["center"]["x"]
    cls.workspace = tempfile.TemporaryDirectory(prefix="cadence-m5-")
    cls.addClassCleanup(cls.workspace.cleanup)
  def _map(self, name, walls):
    return compiled(self.workspace.name, walls, name)
  def _world(self, map_data, spec, robots, dt=0.1, substeps=1, record=False):
    process = WorldProcess(find_godot())
    transport = ZmqTransport(process.endpoint, timeout=60)
    world = World(Recording(transport) if record else transport, process)
    self.addCleanup(world.close)
    world.configure(map_data, spec, robots, dt, substeps)
    return world
  def _rejected(self, world, code, message):
    with self.assertRaises(ProtocolError) as context:
      world.request(message)
    self.assertEqual(context.exception.code, code, context.exception.message)
  def test_high_speed_head_on_approach_is_always_detected(self):
    world = self._world(self._map("open", []), self.fast, ["a", "b"])
    distance, speed = 3.0, 30.0
    for lateral in [0.0, 0.3, 0.53, 0.56]:
      with self.subTest(lateral=lateral):
        world.reset(1, {"a": [0.0, 0.0, 0.0], "b": [distance, lateral, math.pi]})
        result = world.step({"a": [speed, 0.0], "b": [speed, 0.0]})
        if lateral >= 2 * self.radius:
          self.assertEqual(result.events, [])
          self.assertFalse(any(robot.terminated for robot in result.robots.values()))
          self.assertAlmostEqual(result.robots["a"].pose[0], speed * 0.1, places=9)
          continue
        gap = distance - 2 * self.offset - math.sqrt((2 * self.radius) ** 2 - lateral ** 2)
        contact = gap / (2 * speed)
        self.assertEqual([(e["robot"], e["with"], e["other"]) for e in result.events],
                         [("a", "robot", "b"), ("b", "robot", "a")])
        for event in result.events:
          self.assertEqual(event["type"], "collision")
          self.assertAlmostEqual(event["time"], contact, delta=1e-6)
        a, b = result.robots["a"], result.robots["b"]
        self.assertTrue(a.terminated and b.terminated)
        self.assertEqual((a.velocity, b.velocity), ((0.0, 0.0), (0.0, 0.0)))
        separation = math.dist((a.pose[0] + self.offset, a.pose[1]), (b.pose[0] - self.offset, b.pose[1]))
        self.assertGreaterEqual(separation, 2 * self.radius - 1e-12)
        self.assertLessEqual(separation, 2 * self.radius + TOLERANCE)
  def test_thin_wall_cannot_be_tunnelled(self):
    world = self._world(self._map("thin", [wall("thin", 2.0, 0.0, 0.02, 4.0)]), self.fast, ["r"])
    world.reset(0, {"r": [0.0, 0.0, 0.0]})
    result = world.step({"r": [30.0, 0.0]})
    stop = 2.0 - 0.01 - self.radius - self.offset
    self.assertEqual([(e["robot"], e["with"], e["other"]) for e in result.events], [("r", "map", "thin")])
    self.assertAlmostEqual(result.events[0]["time"], stop / 30.0, delta=1e-6)
    self.assertTrue(result.robots["r"].terminated)
    np.testing.assert_allclose(result.robots["r"].pose, [stop, 0.0, 0.0], rtol=0, atol=1e-5)
    self.assertEqual(world.active_robots, [])
    with self.assertRaises(RuntimeError):
      world.step({"r": [0.0, 0.0]})
    self._rejected(world, "invalid_state", protocol.request("step", step=1, actions={}))
  def test_offset_footprint_sweeps_while_turning_in_place(self):
    face = 0.3
    world = self._world(self._map("side", [wall("side", 0.0, face + 0.05, 2.0, 0.1)]), self.fast, ["r"])
    world.reset(0, {"r": [0.0, 0.0, 0.0]})
    result = world.step({"r": [0.0, 20.0]})
    yaw = math.asin((face - self.radius) / self.offset)
    pose = result.robots["r"].pose
    self.assertTrue(result.robots["r"].terminated)
    np.testing.assert_allclose(pose, [0.0, 0.0, yaw], rtol=0, atol=1e-4)
    clearance = face - self.offset * math.sin(pose[2]) - self.radius
    self.assertGreaterEqual(clearance, -1e-12)
    self.assertLessEqual(clearance, TOLERANCE)
    self.assertAlmostEqual(result.events[0]["time"], pose[2] / 20.0, delta=1e-12)
  def test_only_geometry_within_body_height_blocks_the_robot(self):
    body = self.spec["body"]
    walls = [wall("rail", 1.0, 0.0, 0.1, 2.0, body["z_max"] + 0.45, body["z_max"] + 0.65),
             wall("kerb", 3.0, 0.0, 0.1, 2.0, body["z_max"], body["z_max"] + 0.2)]
    world = self._world(self._map("heights", walls), self.fast, ["r"], dt=0.01, substeps=10)
    world.reset(0, {"r": [0.0, 0.0, 0.0]})
    result = world.step({"r": [40.0, 0.0]})
    self.assertEqual([(e["with"], e["other"]) for e in result.events], [("map", "kerb")])
  def test_terminated_robot_remains_an_obstacle(self):
    # a stops below a short wall on the line y = lane; b then approaches along that line.
    lane = 2.0 - 0.01 - self.radius
    world = self._world(self._map("block", [wall("block", 0.0, 2.0, 0.6, 0.02)]), self.fast, ["a", "b"])
    world.reset(0, {"a": [0.0, 0.0, math.pi / 2], "b": [3.5, lane, math.pi]})
    first = world.step({"a": [30.0, 0.0], "b": [0.0, 0.0]})
    frozen = first.robots["a"].pose
    self.assertTrue(first.robots["a"].terminated)
    np.testing.assert_allclose(frozen, [0.0, lane - self.offset, math.pi / 2], rtol=0, atol=1e-5)
    self.assertEqual(world.active_robots, ["b"])
    scan = first.robots["b"].scan
    beam = round(-scan.angle_min / scan.angle_increment)
    angle = scan.angle_min + beam * scan.angle_increment
    along = 3.5 - self.spec["lidar"]["mount"]["x"]
    expected = along * math.cos(angle) - math.sqrt(self.radius ** 2 - (along * math.sin(angle)) ** 2)
    self.assertAlmostEqual(float(scan.ranges[beam]), expected, delta=1e-4)
    self._rejected(world, "invalid_argument",
                   protocol.request("step", step=1, actions={"a": [0.0, 0.0], "b": [0.0, 0.0]}))
    second = world.step({"b": [30.0, 0.0]})
    self.assertEqual(list(second.robots), ["b"])
    self.assertEqual([(e["robot"], e["with"], e["other"]) for e in second.events], [("b", "robot", "a")])
    gap = (3.5 - self.offset) - 2 * self.radius
    self.assertAlmostEqual(second.events[0]["time"], 0.1 + gap / 30.0, delta=1e-6)
    self.assertTrue(second.robots["b"].terminated)
  def test_reset_rejects_poses_in_contact(self):
    world = self._world(self._map("post", [wall("post", 0.0, 0.0, 0.2, 0.2)]), self.spec, ["a", "b"])
    for poses in [{"a": [0.0, 0.0, 0.0], "b": [3.0, 0.0, 0.0]},
                  {"a": [-0.1 - self.radius - self.offset, 0.0, 0.0], "b": [3.0, 0.0, 0.0]},
                  {"a": [2.0, 0.0, 0.0], "b": [2.5, 0.0, 0.0]}]:
      with self.subTest(poses=poses):
        self._rejected(world, "invalid_argument", protocol.request("reset", seed=0, poses=poses))
    result = world.reset(0, {"a": [-0.2 - self.radius - self.offset, 0.0, 0.0], "b": [3.0, 0.0, 0.0]})
    self.assertFalse(any(robot.terminated for robot in result.robots.values()))
  def test_parallel_motion_at_tiny_gaps_needs_few_evaluations(self):
    gap, dt, speed = 2e-6, 0.01, 1.0
    face = self.radius + gap
    map_data = self._map("rail", [wall("rail", 0.0, face + 0.05, 20.0, 0.1)])
    def case(label, poses):
      return {"label": label, "dt": dt, "states": [v for pose in poses for v in pose],
              "velocities": [speed, 0.0] * len(poses),
              "end_states": [v for x, y, yaw in poses for v in (x + speed * dt * math.cos(yaw), y + speed * dt * math.sin(yaw), yaw)]}
    cases = [case("tandem", [[0.0, -3.0, 0.0], [2 * self.radius + gap, -3.0, 0.0]]),
             case("side_by_side", [[0.0, -5.0, 0.0], [0.0, -5.0 - 2 * self.radius - gap, 0.0]]),
             case("along_wall", [[0.0, 0.0, 0.0]]),
             case("approaching", [[0.0, -8.0, 0.0], [2 * self.radius + 2 * self.offset + gap, -8.0, math.pi]])]
    paths = {}
    for name, value in [("map", map_data), ("robot", self.spec), ("cases", cases)]:
      paths[name] = f"{self.workspace.name}/cost_{name}.json"
      with open(paths[name], "w", encoding="utf-8") as file:
        json.dump(value, file)
    result = subprocess.run(
      [find_godot(), "--headless", "--path", str(ROOT / "sim"), "--script", "res://tests/collision_cost_test.gd",
       "--", "--map", paths["map"], "--robot", paths["robot"], "--cases", paths["cases"]],
      capture_output=True, text=True, timeout=120)
    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    reports = {item["label"]: item for item in
               (json.loads(line.split(" ", 1)[1]) for line in result.stdout.splitlines() if line.startswith("COLLISION_CASE "))}
    for label in ["tandem", "side_by_side", "along_wall"]:
      self.assertEqual(reports[label]["contacts"], 0, label)
      self.assertLessEqual(reports[label]["evaluations"], 4, label)
    self.assertEqual(reports["approaching"]["contacts"], 2)
  def test_episodes_with_collisions_replay_identically(self):
    corridor = self._map("corridor", [wall("left", 0.0, 1.2, 40.0, 0.2), wall("right", 0.0, -1.2, 40.0, 0.2)])
    robots = ["r0", "r1", "r2", "r3"]
    poses = {robot: [3.0 * index, 0.3 * (-1) ** index, 0.0] for index, robot in enumerate(robots)}
    world = self._world(corridor, self.spec, robots, dt=0.01, substeps=10, record=True)
    def episode():
      start = len(world._transport.replies)
      rng = np.random.default_rng(4)
      world.reset(4, poses)
      events = []
      for _ in range(80):
        if not world.active_robots:
          break
        result = world.step({robot: rng.uniform(-1.0, 1.0, 2).tolist() for robot in world.active_robots})
        events.extend(result.events)
      return world._transport.replies[start:], events
    first, events = episode()
    second, _ = episode()
    self.assertEqual(first, second)
    self.assertTrue(events)
    self.assertEqual([event["time"] for event in events], sorted(event["time"] for event in events))

if __name__ == "__main__":
  unittest.main()
