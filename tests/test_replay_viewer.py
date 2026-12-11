"""Replay viewer scene checks against recorded episodes, run headless."""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest

import yaml

from assets.build import compile_map
from env import EpisodeRecorder, World, load_episode, protocol
from env.world import SIM_DIR, find_godot
from test_milestone8 import fixture
from test_milestone9 import CATALOG, layout, placement, zone
from tools.m3_fixtures import robot_spec
from tools.replay import choose

TOLERANCE = 1e-5

class ReplayViewerTests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.temp = tempfile.TemporaryDirectory()
    cls.folder = Path(cls.temp.name)
    source = cls.folder / "source.yaml"
    source.write_text(yaml.safe_dump(fixture("double_swing")), encoding="utf-8")
    layout = compile_map(source)
    layout["annotations"].append(dict(kind="zone", label="Spawn", id="spawn", center=[-3, 0], size=[1, 1], yaw=0))
    robot = robot_spec()
    robot["lidar"].update(beam_count=30)
    recorder = EpisodeRecorder(cls.folder / "run", include_scans=True)
    with World.launch(recorder=recorder) as world:
      world.configure(layout, robot, ["r0", "r1"], pedestrians=dict(count=3, spawn_regions=["spawn"], goals=["goal"]))
      world.reset(4, {"r0": [-4, -2, 0], "r1": [-4, 2, 0]})
      world.step({"r0": [0, 0], "r1": [0, 0]})
      recorder.mark("start", robot="r1", note="x")
      for index in range(80):
        actions = {robot: [.5, 0] if robot == "r0" else [.3, -.05] for robot in world.active_robots}
        world.step(actions, {"gate": "open"} if index == 5 else None)
    cls.path = cls.folder / "run" / "episodes" / "000001.msgpack"
    cls.episode = load_episode(cls.path)
  @classmethod
  def tearDownClass(cls):
    cls.temp.cleanup()
  def check(self, time, path=None):
    output = self.folder / "check.json"
    output.unlink(missing_ok=True)
    result = subprocess.run([find_godot(), "--headless", "--path", str(SIM_DIR), "--script", "res://viewer/replay.gd",
      "--", "--episode", str(path or self.path), "--time", str(time), "--check", str(output)],
      capture_output=True, text=True, timeout=120)
    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    return json.loads(output.read_text(encoding="utf-8"))
  def interpolate(self, time, getter, angle=None):
    at = min(time / .1, len(self.episode.frames) - 1)
    index = min(int(at), len(self.episode.frames) - 2)
    blend = at - index
    a, b = getter(self.episode.frames[index]), getter(self.episode.frames[index + 1])
    values = [x + (y - x) * blend for x, y in zip(a, b)]
    if angle is not None:
      values[angle] = a[angle] + math.remainder(b[angle] - a[angle], math.tau) * blend
    return values
  def test_robots_pedestrians_and_doors_follow_the_recording(self):
    for time in (0, 1.05, 3.37):
      with self.subTest(time=time):
        scene = self.check(time)
        self.assertEqual(scene["frames"], len(self.episode.frames))
        for robot in ("r0", "r1"):
          x, y, yaw = self.interpolate(time, lambda f: f["robots"][robot]["pose"], 2)
          shown = scene["robots"][robot]
          self.assertAlmostEqual(shown["x"], x, delta=TOLERANCE)
          self.assertAlmostEqual(shown["y"], y, delta=TOLERANCE)
          self.assertAlmostEqual(math.remainder(shown["yaw"] - yaw, math.tau), 0, delta=TOLERANCE)
        for pedestrian, (x, y) in scene["pedestrians"].items():
          expected = self.interpolate(time, lambda f: f["pedestrians"][pedestrian]["pose"][:2])
          self.assertAlmostEqual(x, expected[0], delta=TOLERANCE)
          self.assertAlmostEqual(y, expected[1], delta=TOLERANCE)
        fraction = self.interpolate(time, lambda f: [f["doors"]["gate"]["fraction"]])[0]
        motion = next(a for a in self.episode.config["map"]["annotations"] if a["id"] == "gate")["motion"]
        for leaf, (x, y, yaw) in zip(motion["leaves"], scene["leaves"]["gate"]):
          angle = leaf["closed_yaw"] + leaf["turn"] * fraction
          self.assertAlmostEqual(x, leaf["hinge"][0] + math.cos(angle) * leaf["width"] / 2, delta=TOLERANCE)
          self.assertAlmostEqual(y, leaf["hinge"][1] + math.sin(angle) * leaf["width"] / 2, delta=TOLERANCE)
          self.assertAlmostEqual(math.remainder(yaw - angle, math.tau), 0, delta=TOLERANCE)
    self.assertTrue(0 < self.interpolate(1.05, lambda f: [f["doors"]["gate"]["fraction"]])[0] < 1)
  def test_terminated_robot_stays_at_its_contact_pose(self):
    end = self.episode.index["duration_s"]
    scene = self.check(end)
    last = next(f for f in reversed(self.episode.frames) if "r0" in f["robots"])["robots"]["r0"]["pose"]
    self.assertAlmostEqual(scene["robots"]["r0"]["x"], last[0], delta=TOLERANCE)
    self.assertIn("r0", self.episode.index["terminated"])
  def test_events_match_the_index(self):
    scene = self.check(0)
    self.assertEqual([(e["kind"], e["step"], e["robot"] or None) for e in scene["events"]],
      [(e["kind"], e["step"], e["robot"]) for e in self.episode.index["events"]])
    self.assertIn("mark", [e["kind"] for e in scene["events"]])
    self.assertIn("collision", [e["kind"] for e in scene["events"]])
    frames = [dict(frame) for frame in self.episode.frames]
    frames[1]["events"] = [dict(type="alarm", zone="ward", time=0.1), dict(type="collision", robot="r0", time=0.1),
                           dict(robot=7, other=None)]
    unknown = self.path.with_name("unknown-events.msgpack")
    unknown.write_bytes(b"".join(protocol.encode(item) for item in [self.episode.header, *frames]))
    self.assertEqual(self.check(0, unknown)["events"], scene["events"])
  def test_obstacle_part_transforms_and_legacy_episode(self):
    start = {"r": [-4, -2, 0]}
    scene = layout(annotations=[zone("park", 2, 2, 3, 3)])
    robot = robot_spec()
    robot["lidar"]["beam_count"] = 3
    initial = [2, 2, .7]
    recorder = EpisodeRecorder(self.folder / "obstacles")
    with World.launch(recorder=recorder) as world:
      world.configure(scene, robot, start, obstacles=placement(("work_cart", 1, "park")))
      world.reset(7, start, obstacles={"work_cart_0": initial})
      world.step({"r": [0, 0]})
    path = self.folder / "obstacles" / "episodes" / "000001.msgpack"
    first = self.check(0, path)["obstacles"]["work_cart_0"]
    self.assertEqual(first, self.check(.1, path)["obstacles"]["work_cart_0"])
    self.assertEqual(len(first), len(CATALOG["work_cart"]["parts"]))
    for source, shown in zip(CATALOG["work_cart"]["parts"], first):
      x, y = source["center"]
      c, s = math.cos(initial[2]), math.sin(initial[2])
      expected = [initial[0] + c*x - s*y, initial[1] + s*x + c*y, (source["z_min"] + source["z_max"])/2]
      self.assertEqual(len(shown["center"]), 3)
      for a, b in zip(shown["center"], expected):
        self.assertAlmostEqual(a, b, delta=TOLERANCE)
      for a, b in zip(shown["size"], [*source["size"], source["z_max"] - source["z_min"]]):
        self.assertAlmostEqual(a, b, delta=TOLERANCE)
      self.assertAlmostEqual(shown["yaw"], initial[2] + source["yaw"], delta=TOLERANCE)
    legacy = self.path.with_name("legacy.msgpack")
    legacy.write_bytes(b"".join(protocol.encode(frame) for frame in [
      dict(self.episode.header, format_version=1, protocol=4), *self.episode.frames]))
    self.assertEqual(self.check(.1, legacy)["obstacles"], {})
  def test_truncated_episode_and_bad_input(self):
    truncated = self.folder / "run" / "episodes" / "000002.msgpack"
    truncated.write_bytes(self.path.read_bytes()[:-7])
    self.assertEqual(self.check(1, truncated)["frames"], len(self.episode.frames) - 1)
    truncated.unlink()
    result = subprocess.run([find_godot(), "--headless", "--path", str(SIM_DIR), "--script", "res://viewer/replay.gd",
      "--", "--episode", str(self.folder / "missing.msgpack")], capture_output=True, text=True, timeout=120)
    self.assertEqual(result.returncode, 1)
    self.assertIn("Cannot read episode", result.stdout + result.stderr)
  def test_launcher_chooses_episodes(self):
    self.assertEqual(choose(self.path, False), self.path)
    self.assertEqual(choose(self.folder / "run", True), self.path)
    with self.assertRaises(SystemExit):
      choose(self.folder / "missing", False)

if __name__ == "__main__":
  unittest.main()
