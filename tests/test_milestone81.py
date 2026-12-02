import unittest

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
    DoorCompiler([wall("park_wall", 1, -1.48, 2.1, 1)]).compile(self.opening(), source)
    with self.assertRaisesRegex(ValueError, "gate"):
      DoorCompiler([wall("deep_wall", 1, -1.4, 2.1, 1)]).compile(self.opening(), source)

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
