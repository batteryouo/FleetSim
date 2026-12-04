import unittest

from test_milestone8 import fixture
from tools.m3_fixtures import wall
import test_milestone8 as harness
from test_milestone8 import STOP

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
