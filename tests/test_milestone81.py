import unittest
import math

from assets.doors import DoorCompiler
from test_milestone8 import fixture, HALF_PI
from tools.m3_fixtures import wall
import test_milestone8 as harness
from test_milestone8 import STOP

class DoorToleranceTests(unittest.TestCase):
  def opening(self):
    return dict(id="gate", center=[0, 0], width=2, yaw=HALF_PI)
  def test_own_jamb_contact_and_distant_penetration(self):
    source = fixture()["doors"][0]
    source["leaves"][0].update(hinge=[0, -1], width=1.97)
    compiler = DoorCompiler([wall("own_jamb", 0, -1.5, .2, 1)])
    compiler.compile(self.opening(), source)
    for obstacle in [wall("post", .9, -.1, .08, .08),
                     wall("intrusion", .2, -.95, .3, .1)]:
      with self.assertRaisesRegex(ValueError, "gate"):
        DoorCompiler([wall("own_jamb", 0, -1.5, .2, 1), obstacle]).compile(self.opening(), source)
  def test_parked_contact_and_deep_wall_penetration(self):
    source = fixture()["doors"][0]
    DoorCompiler([wall("park_wall", 1, -1.4895, 2.1, 1)]).compile(self.opening(), source)
    with self.assertRaisesRegex(ValueError, "gate"):
      DoorCompiler([wall("deep_wall", 1, -1.4, 2.1, 1)]).compile(self.opening(), source)
  def test_latch_contact_is_reported(self):
    source = fixture()["doors"][0]
    compiler = DoorCompiler([wall("gate_jambs_segment1", 0, .98, .024, .02)])
    compiler.compile(self.opening(), source)
    self.assertTrue(compiler.diagnostics)
    self.assertEqual({d["reason"] for d in compiler.diagnostics}, {"own_jamb"})
    self.assertTrue(all(d["door"] == "gate" for d in compiler.diagnostics))
  def test_drafting_overlap_at_closed_and_intermediate_poses(self):
    source = fixture()["doors"][0]
    for x, y in [(0, .4), (.65, -.32)]:
      compiler = DoorCompiler([wall("draft_stroke", x, y, .024, .03)])
      compiler.compile(self.opening(), source)
      overlaps = [d for d in compiler.diagnostics if d["depth"] > .001]
      self.assertTrue(overlaps)
      for d in overlaps:
        self.assertLessEqual(d["depth_bound"], .04+1e-6)
        self.assertLessEqual(d["length_bound"], .15+1e-6)
        self.assertEqual(d["primitive"], "draft_stroke")
  def test_long_parallel_overlap_is_rejected(self):
    source = fixture()["doors"][0]
    compiler = DoorCompiler([wall("long_wall", .005, .4, .024, .6)])
    with self.assertRaisesRegex(ValueError, "gate.*long_wall"):
      compiler.compile(self.opening(), source)
    self.assertGreater(compiler.rejections[0]["length"], .15)
  def test_long_overlap_between_initial_samples_is_rejected(self):
    source = fixture()["doors"][0]
    angle = HALF_PI*(1-.37)
    obstacle = wall("thin_long_wall", .8*math.cos(angle), -.97+.8*math.sin(angle),
                    .4, .004, yaw=angle)
    with self.assertRaisesRegex(ValueError, "gate.*thin_long_wall"):
      DoorCompiler([obstacle]).compile(self.opening(), source)

class RoutingTests(unittest.TestCase):
  setUp = harness.DoorTests.setUp
  compile = harness.DoorTests.compile
  world = harness.DoorTests.world
  def test_isolated_agent_idles_then_retries_on_open(self):
    spec = fixture()
    spec["walls"].extend([wall("top", 0, 3, 11, .2), wall("bottom", 0, -3, 11, .2),
                          wall("left", -5, 0, .2, 6), wall("right", 5, 0, .2, 6)])
    w = self.world(self.compile(spec), spawn=[-2, 0])
    initial = w.reset(1, {"r": [-4, 2, 0]}).pedestrians["pedestrian_0"].pose
    for _ in range(20):
      obs = w.step(STOP)
      self.assertEqual(obs.pedestrians["pedestrian_0"].pose, initial)
    for _ in range(100):
      obs = w.step(STOP, {"gate": "open"})
    self.assertGreater(obs.pedestrians["pedestrian_0"].pose[0], 0)
