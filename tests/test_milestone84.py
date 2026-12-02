import copy
import math
import unittest

from assets.doors import (DoorCompiler, CLAMP_ANGLE_TOLERANCE, MIN_OPEN_ANGLE,
                          MAX_CLAMP_ANGLE, MAX_OPEN_INTRUSION, _overlap, _pose,
                          _open_clear_width)
from test_milestone8 import fixture, HALF_PI
from tools.m3_fixtures import wall

class ClampTests(unittest.TestCase):
  def opening(self):
    return dict(id="gate", center=[0, 0], width=2, yaw=HALF_PI)
  def compile(self, source=None, obstacles=None):
    self.compiler = DoorCompiler(obstacles or [wall("stop_wall", 1, -1.48, 2.1, 1)])
    return self.compiler.compile(self.opening(), source or fixture()["doors"][0])
  def clamps(self):
    return [r for r in self.compiler.diagnostics if r["reason"] == "clamped"]
  def test_small_overshoot_compiles_and_preserves_inputs(self):
    source = fixture()["doors"][0]
    original = copy.deepcopy(source)
    result = self.compile(source)
    self.assertEqual(source, original)
    leaf = result["leaves"][0]
    self.assertLess(abs(leaf["turn"]), HALF_PI)
    self.assertGreaterEqual(abs(leaf["turn"]), MIN_OPEN_ANGLE)
    self.assertAlmostEqual(leaf["open_yaw"], leaf["closed_yaw"]+leaf["turn"])
    record = self.clamps()[0]
    self.assertEqual(record["primitive"], "stop_wall")
    self.assertTrue(record["accepted"])
    self.assertGreaterEqual(record["open_clear_width"], 2-MAX_OPEN_INTRUSION)
    # Certify the result with the unchanged full-sweep predicate.
    checker = DoorCompiler([wall("stop_wall", 1, -1.48, 2.1, 1)])
    checker.diagnostics, checker.rejections = [], []
    checker.door_id, checker.leaf_index, checker.intervals = "gate", 0, 0
    checker._check_sweep(leaf, 0, 1, _pose(leaf, 0), _pose(leaf, 1), checker.walls)
    extra = dict(leaf, turn=leaf["turn"]-CLAMP_ANGLE_TOLERANCE)
    depth, extent = _overlap(extra, 1, checker.walls[0][1])
    self.assertTrue(depth > .04 or extent > .15)
  def test_clamp_above_maximum_removal_fails(self):
    source = fixture()["doors"][0]
    source["leaves"][0]["open_yaw"] = -math.pi/6
    with self.assertRaisesRegex(ValueError, "gate.*stop_wall"):
      self.compile(source)
    r = self.clamps()[0]
    self.assertGreater(abs(r["original_turn_deg"]-r["clamped_turn_deg"]), math.degrees(MAX_CLAMP_ANGLE))
    self.assertFalse(r["accepted"])
    self.assertIn("open_clear_width", r)
  def test_clamp_below_minimum_angle_fails(self):
    with self.assertRaisesRegex(ValueError, "gate.*early_stop"):
      self.compile(obstacles=[wall("early_stop", 1, -.77, .2, .2)])
    self.assertLess(abs(self.clamps()[0]["clamped_turn_deg"]), math.degrees(MIN_OPEN_ANGLE))
  def test_late_post_contact_is_clamped_instead_of_rejected(self):
    result = self.compile(obstacles=[wall("post", 1, -.97, .2, .2)])
    self.assertLess(abs(result["leaves"][0]["turn"]), HALF_PI)
    self.assertTrue(self.clamps()[0]["accepted"])
  def test_intrusion_rejects_a_geometrically_safe_clamp(self):
    source = fixture()["doors"][0]
    source["leaves"][0]["hinge"] = [-.3, -.951]
    with self.assertRaisesRegex(ValueError, "gate.*stop_wall"):
      self.compile(source, [wall("stop_wall", 1, -1.401, 2.1, 1)])
    r = self.clamps()[0]
    self.assertGreaterEqual(abs(r["clamped_turn_deg"]), math.degrees(MIN_OPEN_ANGLE))
    self.assertLess(r["open_clear_width"], 2-MAX_OPEN_INTRUSION)
    self.assertFalse(r["accepted"])
  def test_each_double_leaf_is_independent(self):
    for kind in ["double_swing", "unequal_double"]:
      source = fixture(kind)["doors"][0]
      source["leaves"][0].update(hinge=[0, -.98], width=.98 if kind == "double_swing" else 1.25)
      source["leaves"][1].update(hinge=[0, .98], width=1.96-source["leaves"][0]["width"])
      result = self.compile(source)
      self.assertEqual([r["leaf"] for r in self.clamps()], [0])
      self.assertLess(abs(result["leaves"][0]["turn"]), HALF_PI)
      self.assertEqual(result["leaves"][1]["turn"], HALF_PI)
  def test_sliding_is_never_clamped(self):
    with self.assertRaisesRegex(ValueError, "gate.*track_obstacle"):
      self.compile(fixture("sliding")["doors"][0], [wall("track_obstacle", .14, 2.5, .2, .2)])
    self.assertFalse(self.clamps())
  def test_clear_width_matches_map_spec_unbuffered_oracle(self):
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from tools.validate_map import clear_width
    result = self.compile()
    polygons = [Polygon(p) for _, p, _ in self.compiler.walls]
    polygons.extend(Polygon(_pose(leaf, 1)) for leaf in result["leaves"])
    expected = clear_width(self.opening(), unary_union(polygons))
    self.assertAlmostEqual(_open_clear_width(self.opening(), result["leaves"], self.compiler.walls), expected)
