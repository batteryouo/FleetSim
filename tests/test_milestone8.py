"""Synthetic door compilation and headless lockstep acceptance tests."""
import json
import subprocess
import math
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import yaml

from assets.build import compile_map
from env import World, ProtocolError, protocol
from env.world import SIM_DIR, find_godot
from tools.m3_fixtures import robot_spec, wall

HALF_PI = math.pi / 2
STOP = {"r": [0, 0]}
START = {"r": [-1.5, 0, 0]}

def fixture(kind="single_swing"):
  first = dict(hinge=[0, -.97], width=1.94, closed_yaw=HALF_PI, open_yaw=0, swing=-1)
  leaves = [first]
  if kind in ("double_swing", "unequal_double"):
    first["width"] = .97 if kind == "double_swing" else 1.25
    leaves.append(dict(hinge=[0, .97], width=1.94-first["width"], closed_yaw=-HALF_PI, open_yaw=0, swing=1))
  if kind == "sliding":
    leaves = [dict(hinge=[.14, -.97], width=1.94, closed_yaw=HALF_PI, slide_offset=[0, 2])]
  return dict(version=1, id="doors", walls=[wall("divider", 0, 0, 6, .2, yaw=HALF_PI)],
    annotations = [dict(id="goal", kind="point", label="Goal", point=[4, 0], nav_point=[4, 0])],
    doors = [dict(id="gate", room="goal", wall="divider", offset=0, width=2, nav_point=[0, 0],
                kind=kind, leaves=leaves, close_seconds=.1)])

class DoorTests(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.folder = Path(temp.name)
    self.robot = robot_spec()
    self.robot.update(max_linear_velocity=40, max_linear_acceleration=1e6)
    self.robot["lidar"].update(beam_count=3, angle_min=-HALF_PI, angle_max=HALF_PI)
  def compile(self, source=None):
    path = self.folder/"source.yaml"
    path.write_text(yaml.safe_dump(source or fixture()), encoding="utf-8")
    return compile_map(path)
  def world(self, layout=None, spawn=None):
    w = World.launch()
    self.addCleanup(w.close)
    m = layout or self.compile()
    options = None
    if spawn:
      m["annotations"].append(dict(kind="zone", label="Spawn", id="spawn", center=spawn, size=[.001, .001], yaw=0))
      options = dict(count=1, spawn_regions=["spawn"], goals=["goal"], observe=True)
    w.configure(m, self.robot, ["r"], .1, 1, pedestrians=options)
    return w
  def test_compiler_rejects_bad_fit_timing_and_interior_sweep(self):
    for changes in (dict(width=2.1), dict(width=1), dict(hinge=[0, .1]), dict(swing=1),
                    dict(swing=0), dict(open_yaw=HALF_PI), dict(width=float("nan"))):
      spec = fixture()
      spec["doors"][0]["leaves"][0].update(changes)
      with self.assertRaisesRegex(ValueError, "gate"):
        self.compile(spec)
    for x, y in ((0, .4), (1, -.97), (.91, .21)):
      spec = fixture()
      spec["walls"].append(wall("post", x, y, .001, .001))
      with self.assertRaisesRegex(ValueError, "gate.*post"):
        self.compile(spec)
    spec = fixture()
    spec["doors"][0]["close_seconds"] = 0
    with self.assertRaisesRegex(ValueError, "gate"):
      self.compile(spec)
  def test_all_kinds_closed_and_parked(self):
    for kind in ("single_swing", "double_swing", "unequal_double", "sliding"):
      with self.subTest(kind=kind):
        layout = self.compile(fixture(kind))
        self.assertEqual(layout["version"], 2)
        w = self.world(layout)
        obs = w.reset(1, START)
        self.assertEqual(obs.doors["gate"].state, "closed")
        x = .14 if kind == "sliding" else 0
        self.assertAlmostEqual(obs.robots["r"].scan.ranges[1], 1.28+x, delta=1e-5)
        obs = w.step({"r": [30, 0]})
        self.assertTrue(obs.robots["r"].terminated)
        self.assertEqual([(e["with"], e["other"]) for e in obs.events], [("door", "gate")])
        self.assertAlmostEqual(obs.events[0]["time"], (1.5+x-.02-.338)/30, delta=1e-6)
        obs = w.reset(1, START, {"gate": "open"})
        self.assertTrue(math.isinf(obs.robots["r"].scan.ranges[1]))
        self.assertFalse(w.step({"r": [30, 0]}).events)
        w.close()
  def test_partial_pose_and_atomic_rejection(self):
    w = self.world()
    w.reset(1, START)
    for _ in range(5):
      obs = w.step(STOP, {"gate": "open"})
    self.assertAlmostEqual(obs.doors["gate"].fraction, .5)
    self.assertAlmostEqual(obs.robots["r"].scan.ranges[1], 1.3+.97-.02*math.sqrt(2), delta=1e-5)
    for commands in ({"gate": "closed"}, {"gate": "close", "bad": "open"}, []):
      with self.assertRaisesRegex(ProtocolError, "invalid_argument"):
        w.step(STOP, commands)
    with self.assertRaisesRegex(ProtocolError, "contact.*gate"):
      w.reset(2, {"r": [0, 0, 0]})
    obs = w.step({"r": [30, 0]})
    self.assertEqual(obs.step, 6)
    self.assertEqual(obs.events[0]["other"], "gate")
    self.assertGreater(obs.robots["r"].pose[0], .35)
  def test_sweep_blocks_between_clear_endpoints_and_can_reverse(self):
    w = self.world()
    w.reset(2, {"r": [.85, 0, 0]}, {"gate": "open"})
    d = w.step(STOP, {"gate": "close"}).doors["gate"]
    self.assertEqual((d.state, d.fraction, d.blocked), ("closing", 1, True))
    self.assertFalse(w.step(STOP, {"gate": "open"}).doors["gate"].blocked)
    self.assertTrue(w.step(STOP, {"gate": "close"}).doors["gate"].blocked)
    self.assertEqual(w.step({"r": [20, 0]}).doors["gate"].state, "closed")
  def test_pedestrian_holds_then_clears(self):
    w = self.world(spawn=[.85, 0])
    w.reset(2, START, {"gate": "open"})
    self.assertTrue(w.step(STOP, {"gate": "close"}).doors["gate"].blocked)
    for _ in range(60):
      obs = w.step(STOP)
    self.assertEqual(obs.doors["gate"].state, "closed")
  def test_pedestrian_detours_and_replans_after_opening(self):
    w = self.world(spawn=[-3, 0])
    for open_door in (False, True):
      w.reset(3, {"r": [-4, -2, 0]})
      for i in range(240):
        obs = w.step(STOP, {"gate": "open"} if open_door and i == 1 else {})
        x, y, _ = obs.pedestrians["pedestrian_0"].pose
        if x >= 0:
          self.assertTrue(abs(y) < .75 if open_door else abs(y) > 3)
          break
      else:
        self.fail("Pedestrian did not cross")
  def test_deterministic_bytes_and_legacy_maps(self):
    def run(command):
      w = self.world(spawn=[-3, 0])
      w.reset(2, {"r": [-4, -2, 0]})
      replies = []
      for i in range(20):
        message = protocol.request("step", step=i, actions=STOP, doors={"gate": command} if i == 5 else {})
        replies.append(w._transport.request(protocol.encode(message)))
        self.assertEqual(protocol.decode(replies[-1])["step"], i+1)
      w.close()
      return replies
    first = run("open")
    self.assertEqual(first, run("open"))
    other = run("close")
    self.assertEqual(first[:5], other[:5])
    self.assertNotEqual(first[5], other[5])
    m = self.compile()
    for a in m["annotations"]:
      a.pop("motion", None)
    w = self.world(m)
    raw = w.request(protocol.request("reset", seed=2, poses=START))
    m["version"] = 1
    w.configure(m, self.robot, START, .1, 1)
    self.assertEqual(w.request(protocol.request("reset", seed=2, poses=START)), raw)
    with self.assertRaisesRegex(ProtocolError, "leafless"):
      w.step(STOP, {"gate": "open"})
    for version in (1, 2, 3):
      with self.assertRaisesRegex(ProtocolError, "protocol_version"):
        w.request(dict(protocol=version, type="close"))
  def test_independent_lidar_snapshot_and_static_loader(self):
    for name, data in [("map", self.compile()), ("robot", self.robot)]:
      (self.folder/name).write_text(json.dumps(data), encoding="utf-8")
    result = subprocess.run([find_godot(), "--headless", "--path", str(SIM_DIR), "--script",
      "res://tests/door_snapshot_test.gd", "--", str(self.folder/"map"), str(self.folder/"robot")],
      capture_output = True, text=True, timeout=30)
    self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
    self.assertIn("DOOR_SNAPSHOT_PASS", result.stdout)
  def test_unreachable_goal_switches_to_reachable_goal(self):
    spec = fixture()
    spec["walls"].extend([wall("top", 0, 3, 11, .2), wall("bottom", 0, -3, 11, .2),
                          wall("left", -5, 0, .2, 6), wall("right", 5, 0, .2, 6)])
    m = self.compile(spec)
    m["annotations"].extend([dict(kind="zone", id="spawn", label="Spawn", center=[-2, 0], size=[.001, .001], yaw=0),
                             dict(kind="point", id="local", label="Local", point=[-4, 0], nav_point=[-4, 0])])
    with World.launch() as w:
      w.configure(m, self.robot, ["r"], .1, 1, pedestrians=dict(count=1, observe=True, spawn_regions=["spawn"]))
      for seed in range(16):
        obs = w.reset(seed, {"r": [3, 2, 0]}, {"gate": "open"})
        if math.cos(obs.pedestrians["pedestrian_0"].pose[2]) > .9:
          break
      else:
        self.fail("Expected a goal across the divider")
      w.step(STOP, {"gate": "close"})
      for _ in range(20):
        obs = w.step(STOP)
      self.assertLess(obs.pedestrians["pedestrian_0"].pose[0], -3)
  def test_reset_defaults_and_offset_disc_block_opening(self):
    spec = fixture()
    spec["doors"][0].update(open_seconds=.1, default_state="open")
    w = self.world(self.compile(spec))
    self.assertEqual(w.reset(1, START).doors["gate"].state, "open")
    # The axle clears the far end of the parked panel, but the offset disc does not.
    w.reset(1, {"r": [2.25, -.97, math.pi]}, {"gate": "closed"})
    d = w.step(STOP, {"gate": "open"}).doors["gate"]
    self.assertEqual((d.state, d.fraction, d.blocked), ("opening", 0, True))
    self.assertEqual(w.reset(1, START).doors["gate"].state, "open")
  def test_validation_uses_permanent_openings(self):
    from tools.validate_map import validate_geometry
    spec = fixture()
    spec["walls"].extend([wall("top", 0, 3, 11, .2), wall("bottom", 0, -3, 11, .2),
                          wall("left", -5, 0, .2, 6), wall("right", 5, 0, .2, 6)])
    m = self.compile(spec)
    config = dict(bounds=dict(center=[0, 0], size=[12, 8], yaw=0), start="goal", targets=["gate"])
    report = validate_geometry(m, self.robot, config)
    self.assertTrue(report["ok"], report)
    self.assertAlmostEqual(report["clear_widths"]["gate"], 2)
    for a in m["annotations"]:
      a.pop("motion", None)
    self.assertEqual(validate_geometry(m, self.robot, config), report)
  def test_capacity_includes_leaves(self):
    project = self.folder/"sim"
    for part in ("bridge", "native", "robots", "sensors", "transport", "world"):
      shutil.copytree(SIM_DIR/part, project/part)
    settings = (SIM_DIR/"project.godot").read_text(encoding="utf-8")
    (project/"project.godot").write_text(settings.replace("[physics]",
      "[physics]\njolt_physics_3d/limits/max_bodies=8"), encoding="utf-8")
    with patch("env.world.SIM_DIR", project):
      w = self.world()
    w.reset(1, START)
    spec = fixture("double_swing")
    spec["walls"].extend(wall(f"post{i}", 20*i, 20, 1, 1) for i in range(4))
    layout = self.compile(spec)
    with self.assertRaisesRegex(ProtocolError, "Jolt bodies.*max_bodies"):
      w.configure(layout, self.robot, START)
    self.assertEqual(w.step(STOP).doors["gate"].state, "closed")
    for a in layout["annotations"]:
      a.pop("motion", None)
    w.configure(layout, self.robot, START)
