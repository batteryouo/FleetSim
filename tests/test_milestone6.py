import copy
import json
import math
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Polygon

from assets.build import ROOT
from env import protocol
from env.protocol import ProtocolError
from tests.test_milestone4 import launch
from tools.m3_fixtures import compiled, robot_spec, wall

class Milestone6Tests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.workspace = tempfile.TemporaryDirectory(prefix="cadence-m6-")
    cls.addClassCleanup(cls.workspace.cleanup)
    cls.spec = robot_spec()
    cls.walls = [wall("north", 0, 3.1, 12.4, 0.2), wall("south", 0, -3.1, 12.4, 0.2),
                 wall("east", 6.1, 0, 0.2, 6), wall("west", -6.1, 0, 0.2, 6)]
    cls.map = compiled(cls.workspace.name, cls.walls, "pedestrian_corridor")
    cls.map["annotations"] = [cls.goal("left", -4, 0), cls.goal("right", 4, 0),
                              {"id": "spawn", "kind": "zone", "label": "spawn", "center": [-3, 0],
                               "size": [3, 4], "yaw": 0}]
    cls.poses = {"r": [-5.5, -2.5, 0]}
  @staticmethod
  def goal(identifier, x, y):
    return {"id": identifier, "kind": "point", "label": identifier, "point": [x, y], "nav_point": [x, y]}
  def world(self, options=None, map_data=None, poses=None, spec=None, dt=0.01, substeps=10, record=False):
    world = launch(record)
    self.addCleanup(world.close)
    world.configure(map_data or self.map, spec or self.spec, list(poses or self.poses), dt, substeps, pedestrians=options)
    return world
  def test_seeded_trajectories_are_identical_across_processes_and_resets(self):
    replies = []
    for seed in [71, 71, 72]:
      world = self.world({"count": 4, "spawn_regions": ["spawn"], "observe": True}, record=True)
      world.reset(seed, self.poses)
      for _ in range(60):
        world.step({"r": [0, 0]})
      replies.append(world._transport.replies[1:].copy())
      if seed == 71:
        start = len(world._transport.replies)
        world.reset(seed, self.poses)
        for _ in range(60):
          world.step({"r": [0, 0]})
        self.assertEqual(world._transport.replies[start:], replies[-1])
      world.close()
    self.assertEqual(replies[0], replies[1])
    self.assertNotEqual(replies[0], replies[2])
  def test_long_rollout_avoids_walls_and_bodies_and_reaches_goals_and_pauses(self):
    map_data = copy.deepcopy(self.map)
    obstacle = wall("divider", 0, 0, 0.12, 2.4)
    map_data["primitives"].append({**obstacle, "type": "box"})
    world = self.world({"count": 4, "spawn_regions": ["spawn"], "observe": True}, map_data)
    observation = world.reset(93, self.poses)
    walls = [Polygon([(w["center"][0] + sx * w["size"][0] / 2, w["center"][1] + sy * w["size"][1] / 2)
                      for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]) for w in self.walls + [obstacle]]
    stationary_at_goal = 0
    distance_walked = 0
    for _ in range(450):
      previous = observation.pedestrians
      observation = world.step({"r": [0, 0]})
      pedestrians = list(observation.pedestrians.values())
      for index, pedestrian in enumerate(pedestrians):
        start = previous[f"pedestrian_{index}"].pose[:2]
        segment = LineString([start, pedestrian.pose[:2]])
        distance_walked += math.dist(start, pedestrian.pose[:2])
        self.assertGreaterEqual(min(segment.distance(w) for w in walls), 0.25 - 1e-9)
        for other in pedestrians[index + 1:]:
          self.assertGreaterEqual(math.dist(pedestrian.pose[:2], other.pose[:2]), 0.5 - 1e-9)
        self.assertTrue(all(math.dist(leg, pedestrian.pose[:2]) + 0.06 <= 0.25 for leg in pedestrian.legs))
        at_goal = min(math.dist(pedestrian.pose[:2], p) for p in [(-4, 0), (4, 0)]) <= 0.6
        stationary_at_goal += at_goal and math.hypot(*pedestrian.velocity) < 1e-12
    self.assertGreater(distance_walked, 25)
    self.assertGreater(stationary_at_goal, 10)
  def test_synthetic_crowd_keeps_moving_for_3000_steps(self):
    map_data = json.loads((ROOT / "sim/generated/synthetic_ward.json").read_text(encoding="utf-8"))
    map_data["annotations"].append({"id": "crowd_spawn", "kind": "zone", "label": "Crowd spawn",
                                    "center": [6, 0], "size": [10, 2.8], "yaw": 0})
    poses = {f"r{i}": [2 + 4 * i, 5, 0] for i in range(3)}
    boxes = [p for p in map_data["primitives"] if p["z_min"] <= 1.8 and p["z_max"] >= 0]
    centers = np.array([p["center"] for p in boxes])
    half_sizes = np.array([p["size"] for p in boxes]) / 2
    cosines = np.cos([p["yaw"] for p in boxes])
    sines = np.sin([p["yaw"] for p in boxes])
    goals = np.array([a["nav_point"] for a in map_data["annotations"] if a["kind"] == "point"])
    for seed in [1, 2]:
      with self.subTest(seed=seed):
        world = self.world({"count": 20, "spawn_regions": ["crowd_spawn"], "observe": True,
                            "avoid_robots": True}, map_data, poses)
        world.reset(seed, poses)
        mean_speeds, moving_counts, walking_counts = [], [], []
        for step in range(3000):
          observation = world.step({robot: [0, 0] for robot in poses})
          self.assertEqual(observation.events, [])
          pedestrians = list(observation.pedestrians.values())
          positions = np.array([p.pose[:2] for p in pedestrians])
          speeds = np.linalg.norm([p.velocity for p in pedestrians], axis=1)
          delta = positions[:, None, :] - centers
          local_x = delta[:, :, 0] * cosines + delta[:, :, 1] * sines
          local_y = -delta[:, :, 0] * sines + delta[:, :, 1] * cosines
          outside = np.maximum(np.abs(np.stack([local_x, local_y], axis=2)) - half_sizes, 0)
          self.assertGreaterEqual(float(np.min(np.linalg.norm(outside, axis=2))), 0.25 - 1e-9)
          pairs = positions[:, None, :] - positions[None, :, :]
          distances = np.linalg.norm(pairs, axis=2)
          np.fill_diagonal(distances, np.inf)
          self.assertGreaterEqual(float(np.min(distances)), 0.5 - 1e-9)
          legs = np.array([p.legs for p in pedestrians])
          self.assertLessEqual(float(np.max(np.linalg.norm(legs - positions[:, None, :], axis=2))) + 0.06, 0.25)
          # A paused pedestrian must be within the arrival radius of some goal. Exclude that
          # ambiguous region without requiring additional ground-truth protocol fields.
          walking = np.min(np.linalg.norm(positions[:, None, :] - goals, axis=2), axis=1) > 0.6
          mean_speeds.append(float(np.mean(speeds)))
          walking_counts.append(int(np.sum(walking)))
          moving_counts.append(int(np.sum(walking & (speeds > 0.05))))
        rolling_speed = np.convolve(mean_speeds, np.ones(100) / 100, mode="valid")
        rolling_walking = np.convolve(walking_counts, np.ones(100), mode="valid")
        rolling_moving = np.convolve(moving_counts, np.ones(100), mode="valid")
        self.assertGreater(float(np.min(rolling_speed)), 0.3, f"seed={seed}, slowest 10 s window")
        self.assertTrue(np.all(rolling_walking > 0), f"seed={seed}, no walking pedestrians for 10 s")
        self.assertGreater(float(np.min(rolling_moving / rolling_walking)), 0.5,
                           f"seed={seed}, non-paused majority stopped in a 10 s window")
        print(f"CROWD_ACTIVITY seed={seed} mean_speed={np.mean(mean_speeds):.4f} "
              f"min_window_speed={np.min(rolling_speed):.4f} "
              f"min_walking_fraction={np.min(rolling_moving / rolling_walking):.4f}", flush=True)
        world.close()
  def test_lidar_sees_two_leg_discs_at_expected_ranges(self):
    map_data = copy.deepcopy(self.map)
    map_data["annotations"] = [self.goal("near", 2, 0), self.goal("far", 4, 0)]
    poses = {"r": [0, 0, 0]}
    world = self.world({"count": 1, "observe": True}, map_data, poses)
    observation = world.reset(3, poses)
    pedestrian = observation.pedestrians["pedestrian_0"]
    scan = observation.robots["r"].scan
    origin = (self.spec["lidar"]["mount"]["x"], self.spec["lidar"]["mount"]["y"])
    checked = 0
    for i, actual in enumerate(scan.ranges):
      angle = scan.angle_min + i * scan.angle_increment
      candidates = []
      for leg in pedestrian.legs:
        x, y = leg[0] - origin[0], leg[1] - origin[1]
        along = x * math.cos(angle) + y * math.sin(angle)
        lateral = x * math.sin(angle) - y * math.cos(angle)
        if abs(lateral) < 0.06 and along > 0:
          candidates.append(along - math.sqrt(0.06 ** 2 - lateral ** 2))
      if candidates:
        self.assertAlmostEqual(actual, min(candidates), delta=1e-9)
        checked += 1
    self.assertGreater(checked, 2)
    # A new configuration must not retain any old snapshot discs.
    world.configure(map_data, self.spec, ["r"])
    clean = world.reset(3, poses)
    self.assertIsNone(clean.pedestrians)
    self.assertGreater(float(clean.robots["r"].scan.ranges[len(scan.ranges) // 2]), 5)
  def test_high_speed_robot_cannot_tunnel_through_moving_legs(self):
    map_data = copy.deepcopy(self.map)
    map_data["annotations"] = [self.goal("near", 2, 0), self.goal("far", 4, 0)]
    spec = {**self.spec, "max_linear_velocity": 40, "min_linear_velocity": -40,
            "max_linear_acceleration": 1e6, "max_angular_acceleration": 1e6}
    poses = {"r": [0, 0, 0]}
    world = self.world({"count": 1, "observe": True}, map_data, poses, spec, dt=0.2, substeps=1)
    first = world.reset(3, poses)
    result = world.step({"r": [40, 0]})
    self.assertTrue(result.robots["r"].terminated)
    self.assertEqual([(e["with"], e["other"]) for e in result.events], [("pedestrian", "pedestrian_0")])
    self.assertGreater(result.events[0]["time"], 0)
    self.assertLess(result.events[0]["time"], 0.2)
    self.assertGreater(math.dist(first.pedestrians["pedestrian_0"].pose[:2], result.pedestrians["pedestrian_0"].pose[:2]), 0.1)
  def test_avoidance_flag_and_newly_frozen_robot_recovery(self):
    map_data = copy.deepcopy(self.map)
    map_data["annotations"] = [self.goal("left", -3, 0), self.goal("right", 3, 0)]
    poses = {"r": [0, 0, 0], "observer": [-5.5, -2.5, 0]}
    minimum = {}
    for avoid in [False, True]:
      world = self.world({"count": 1, "observe": True, "avoid_robots": avoid}, map_data, poses)
      world.reset(3, poses)
      closest, hit, escaped, contact_position = math.inf, False, False, None
      for _ in range(120):
        result = world.step({r: [0, 0] for r in world.active_robots})
        p = result.pedestrians["pedestrian_0"]
        distance = math.dist(p.pose[:2], (0.068, 0))
        closest = min(closest, distance)
        if result.events:
          hit = True
          contact_position = p.pose[:2]
        if hit and distance > 0.53 and math.dist(p.pose[:2], contact_position) > 0.3:
          escaped = True
        if hit and escaped:
          break
      minimum[avoid] = closest
      if avoid:
        self.assertFalse(hit)
        self.assertGreaterEqual(closest, 0.52 - 1e-6)
      else:
        self.assertTrue(hit)
        self.assertTrue(escaped)
    self.assertGreater(minimum[True], minimum[False] + 0.05)
  def test_invalid_configs_and_failed_reset_do_not_change_episode_or_rng(self):
    world = self.world({"count": 1, "observe": True}, record=True)
    reference = self.world({"count": 1, "observe": True}, record=True)
    world.reset(7, self.poses)
    reference.reset(7, self.poses)
    baseline = dict(map=self.map, robot_specs={self.spec["id"]: self.spec},
                    robots=[{"id": "r", "spec": self.spec["id"]}], physics_dt=0.01, physics_steps_per_control=10)
    for invalid in [{}, {"count": True}, {"count": -1}, {"count": 1.5}, {"count": 1, "unknown": 0},
                    {"count": 1, "observe": 1}, {"count": 1, "avoid_robots": "yes"},
                    {"count": 1, "goals": []}, {"count": 1, "goals": ["missing"]},
                    {"count": 1, "goals": ["left", "left"]}, {"count": 1, "spawn_regions": ["left"]}]:
      with self.subTest(invalid=invalid), self.assertRaises(ProtocolError) as error:
        world.request(protocol.request("configure", **baseline, pedestrians=invalid))
      self.assertEqual(error.exception.code, "invalid_argument")
    # One body at each fallback goal leaves no legal pedestrian spawn, after deterministic RNG draws.
    dense = self.world({"count": 1, "observe": True}, poses={"a": [-5, -2, 0], "b": [5, -2, 0]}, record=True)
    with self.assertRaises(ProtocolError):
      dense.reset(7, {"a": [-4, 0, 0], "b": [4, 0, 0]})
    valid = {"a": [-5, -2, 0], "b": [5, -2, 0]}
    dense.reset(7, valid)
    fresh = self.world({"count": 1, "observe": True}, poses=valid, record=True)
    fresh.reset(7, valid)
    self.assertEqual(dense._transport.replies[-1], fresh._transport.replies[-1])
    world.step({"r": [0, 0]})
    reference.step({"r": [0, 0]})
    self.assertEqual(world._transport.replies[-1], reference._transport.replies[-1])
  def test_ground_truth_is_omitted_by_default_and_raw_requests_keep_client_synced(self):
    world = self.world({"count": 1}, record=True)
    self.assertIsNone(world.reset(0, self.poses).pedestrians)
    self.assertNotIn("pedestrians", protocol.decode(world._transport.replies[-1]))
    world.step({"r": [0, 0]})
    world.request(protocol.request("reset", seed=0, poses=self.poses))
    self.assertEqual(world.step({"r": [0, 0]}).step, 1)
  def test_continuous_leg_reversal_and_height_intervals(self):
    directory = Path(self.workspace.name)
    for name, value in [("map", self.map), ("robot", self.spec)]:
      (directory / f"{name}.json").write_text(json.dumps(value), encoding="utf-8")
    from env.world import find_godot
    result = subprocess.run([find_godot(), "--headless", "--path", str(ROOT / "sim"),
      "--script", "res://tests/pedestrian_motion_test.gd", "--", str(directory / "map.json"),
      str(directory / "robot.json")], capture_output=True, text=True, timeout=120)
    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    self.assertIn("PEDESTRIAN_MOTION_PASS", result.stdout)
  def test_native_boundary_rejects_unconfigured_use_and_malformed_geometry(self):
    directory = Path(self.workspace.name)
    for name, value in [("map", self.map), ("robot", self.spec)]:
      (directory / f"boundary_{name}.json").write_text(json.dumps(value), encoding="utf-8")
    from env.world import find_godot
    result = subprocess.run([find_godot(), "--headless", "--path", str(ROOT / "sim"),
      "--script", "res://tests/pedestrian_boundary_test.gd", "--", str(directory / "boundary_map.json"),
      str(directory / "boundary_robot.json")], capture_output=True, text=True, timeout=120)
    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    self.assertIn("PEDESTRIAN_BOUNDARY_PASS", result.stdout)

if __name__ == "__main__":
  unittest.main()
