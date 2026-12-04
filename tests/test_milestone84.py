"""Plausible door compilation and compiled-map compatibility checks."""
import copy
import json
import math
import unittest

from assets.doors import DoorCompiler
from test_milestone8 import fixture, HALF_PI
import test_milestone8 as harness
from tools.m3_fixtures import wall

class PlausibleDoorTests(unittest.TestCase):
  def opening(self):
    return dict(id="gate", center=[0, 0], width=2, yaw=HALF_PI)
  def source(self, kind="single_swing"):
    return fixture(kind)["doors"][0]
  def compile(self, source=None, opening=None):
    return DoorCompiler().compile(opening or self.opening(), source or self.source())
  def rejected_leaf(self, changes=None, missing=None, kind="single_swing", reason="gate"):
    source = self.source(kind)
    source["leaves"][0].update(changes or {})
    if missing:
      del source["leaves"][0][missing]
    with self.assertRaisesRegex(ValueError, reason):
      self.compile(source)
  def test_hinge_offset_gaps_and_face_offset_are_accepted(self):
    source = self.source()
    for hinge in [[0, -.9], [.4, -.87]]:
      source["leaves"][0].update(hinge=hinge, width=.5)
      self.assertEqual(self.compile(source)["leaves"][0]["hinge"], hinge)
  def test_sliding_needs_only_nonzero_finite_direction(self):
    source = self.source("sliding")
    for offset in [[0, .001], [10, 3], [-1, 0]]:
      source["leaves"][0]["slide_offset"] = offset
      self.assertEqual(self.compile(source)["leaves"][0]["slide_offset"], offset)
  def test_deterministic_output_preserves_input_and_ignores_drawn_open_angle(self):
    source = self.source()
    source["leaves"][0]["open_yaw"] = "unused drawing metadata"
    saved = copy.deepcopy(source)
    first = self.compile(source)
    self.assertEqual(first, self.compile(source))
    self.assertEqual(json.dumps(first), json.dumps(self.compile(source)))
    self.assertEqual(source, saved)
    self.assertEqual(first["leaves"][0]["open_yaw"], 0)
  def test_defaults_and_per_door_overrides(self):
    source = self.source()
    source.pop("close_seconds")
    motion = self.compile(source)
    self.assertEqual([motion[k] for k in ["height", "thickness", "open_seconds", "close_seconds", "default_state"]],
                     [2.1, .04, 1., 1., "closed"])
    source.update(open_seconds=.3, close_seconds=2, default_state="open")
    self.assertEqual([self.compile(source)[k] for k in ["open_seconds", "close_seconds", "default_state"]], [.3, 2, "open"])
  def test_wrong_leaf_count_is_rejected(self):
    for kind, count in [("single_swing", 2), ("double_swing", 1), ("unequal_double", 1), ("sliding", 0)]:
      source = self.source(kind)
      source["leaves"] = [source["leaves"][0]]*count
      with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, "Door gate: wrong leaf count"):
        self.compile(source)
  def test_invalid_kind_is_rejected(self):
    source = self.source(); source["kind"] = "unknown"
    with self.assertRaisesRegex(ValueError, "Door gate: invalid kind"):
      self.compile(source)
  def test_missing_leaf_fields_are_rejected(self):
    for field in ["hinge", "width", "closed_yaw", "swing"]:
      with self.subTest(field=field): self.rejected_leaf(missing=field)
    self.rejected_leaf(missing="slide_offset", kind="sliding")
    for field in ["kind", "leaves"]:
      source = self.source()
      del source[field]
      with self.assertRaisesRegex(ValueError, "Door gate"):
        self.compile(source)
  def test_nonfinite_numbers_are_rejected(self):
    for value in [math.inf, -math.inf, math.nan]:
      for changes in [dict(width=value), dict(closed_yaw=value), dict(hinge=[0,value])]:
        self.rejected_leaf(changes)
      self.rejected_leaf(dict(slide_offset=[value,1]), kind="sliding")
      with self.assertRaisesRegex(ValueError, "Door gate"):
        self.compile(opening=dict(self.opening(), width=value))
  def test_invalid_widths_are_rejected(self):
    for width in [0, -1, 2.01]:
      self.rejected_leaf(dict(width=width), reason="gate.*leaf width")
    with self.assertRaisesRegex(ValueError, "gate.*opening width"):
      self.compile(opening=dict(self.opening(), width=0))
  def test_invalid_motion_fields_are_rejected(self):
    self.rejected_leaf(dict(slide_offset=[1,0]), reason="gate.*slide_offset")
    self.rejected_leaf(dict(swing=1), kind="sliding", reason="gate.*swing")
    for swing in [0, 2, True]: self.rejected_leaf(dict(swing=swing))
    self.rejected_leaf(dict(slide_offset=[0,0]), kind="sliding", reason="gate.*nonzero")
  def test_bad_coordinates_and_numeric_types_are_rejected(self):
    for value in [[0], [0,1,2], [True,0], ["0",1]]:
      self.rejected_leaf(dict(hinge=value))
      self.rejected_leaf(dict(slide_offset=value), kind="sliding")
    self.rejected_leaf(dict(width="1"))
  def test_double_width_mismatch_is_rejected(self):
    for kind,width in [("double_swing", .8), ("unequal_double", 1.25)]:
      source = self.source(kind)
      source["leaves"][1]["width"] = width
      with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, "gate.*widths disagree"):
        self.compile(source)
  def test_invalid_timing_and_state_are_rejected(self):
    for changes in [dict(open_seconds=0), dict(close_seconds=-1), dict(open_seconds=math.inf),
                    dict(close_seconds=True), dict(default_state="opening")]:
      with self.assertRaisesRegex(ValueError, "Door gate"):
        self.compile(dict(self.source(), **changes))

class CompiledCompatibilityTests(unittest.TestCase):
  setUp = harness.DoorTests.setUp
  compile = harness.DoorTests.compile
  world = harness.DoorTests.world
  def test_source_open_angle_is_not_part_of_schema(self):
    source = fixture()
    source["doors"][0]["leaves"][0]["open_yaw"] = 0
    with self.assertRaisesRegex(ValueError, "gate.*open_yaw"):
      self.compile(source)
  def test_source_wall_crossing_uses_exact_quarter_turn(self):
    for sign in [-1, 1]:
      source = fixture()
      source["doors"][0]["leaves"][0]["swing"] = sign
      source["walls"].append(wall("crossed_wall", .8, -.8, 3, 1))
      layout = self.compile(source)
      motion = next(a["motion"] for a in layout["annotations"] if a["id"]=="gate")
      self.assertEqual(motion["leaves"][0]["turn"], sign*HALF_PI)
  def test_existing_v2_motion_loads_without_recompilation_or_mutation(self):
    layout = self.compile()
    motion = next(a["motion"] for a in layout["annotations"] if a["id"]=="gate")
    self.assertEqual(motion["leaves"][0]["turn"], -HALF_PI)
    legacy = copy.deepcopy(layout)
    leaf = next(a["motion"] for a in legacy["annotations"] if a["id"]=="gate")["leaves"][0]
    leaf.update(turn=-math.pi/3, open_yaw=math.pi/6)
    saved = copy.deepcopy(legacy)
    world = self.world(legacy)
    observation = world.reset(1, harness.START, {"gate":"open"})
    self.assertTrue(math.isfinite(observation.robots["r"].scan.ranges[1]))
    self.assertEqual(legacy, saved)
    world.configure(layout,self.robot,["r"],.1,1)
    self.assertTrue(math.isinf(world.reset(1,harness.START,{"gate":"open"}).robots["r"].scan.ranges[1]))
