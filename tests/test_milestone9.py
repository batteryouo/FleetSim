"""Protocol v5 obstacle placement, sensing, contact and pedestrian coverage."""
import copy
import math
from pathlib import Path

import unittest
from shapely.affinity import rotate, translate
from shapely.geometry import Point, box

from assets.doors import DoorCompiler
from env import ProtocolError, World, protocol
from env.obstacles import load_catalog
from tools.m3_fixtures import robot_spec, wall

CATALOG = load_catalog(Path(__file__).resolve().parents[1] / "spec/obstacles/catalog.yaml")
START = {"r": [-5, -3, 0]}
STOP = {"r": [0, 0]}

def zone(name, x, y, width, depth, yaw=0):
  return dict(id=name, kind="zone", label=name, center=[x, y], size=[width, depth], yaw=yaw)
def point(name, x, y):
  return dict(id=name, kind="point", label=name, point=[x, y], nav_point=[x, y])
def opening(name, x, y):
  return dict(id=name, kind="door", room="goal", center=[x, y], width=2, yaw=0, nav_point=[x, y+2])
def layout(walls=(), annotations=()):
  return dict(version=2, id="fixture", frame="rep103", primitives=[dict(w, type="box") for w in walls],
              annotations=list(annotations))
def placement(*config, observe=True):
  return dict(catalog=CATALOG, observe=observe, placements=[
    dict(type=kind, count=count, regions=list(regions)) for kind, count, *regions in config])
def polygon(part, pose=(0, 0, 0)):
  sx, sy = part["size"]
  shape = box(-sx/2, -sy/2, sx/2, sy/2)
  shape = translate(rotate(shape, part["yaw"], origin=(0, 0), use_radians=True), *part["center"])
  return translate(rotate(shape, pose[2], origin=(0, 0), use_radians=True), *pose[:2])
def bounds(kind, pose):
  part_boxes = [polygon(part).bounds for part in CATALOG[kind]["parts"]]
  envelope = box(min(p[0] for p in part_boxes), min(p[1] for p in part_boxes),
                 max(p[2] for p in part_boxes), max(p[3] for p in part_boxes))
  return translate(rotate(envelope, pose[2], origin=(0, 0), use_radians=True), *pose[:2])

def robot_fixture():
  result = robot_spec()
  result.update(max_linear_velocity=30.0, max_linear_acceleration=1e6)
  result["lidar"].update(beam_count=3, angle_min=-.1, angle_max=.1)
  return result

def constrained_map():
  swing = opening("swing", 3, 1)
  swing["motion"] = DoorCompiler().compile(swing, dict(kind="single_swing", leaves=[
    dict(hinge=[2, 1], width=1.8, closed_yaw=0, swing=1)]))
  return layout([wall("blocking_wall", 0, .5, .4, 6)],
    [zone("park", 1.8, 1.5, 9, 8, .23), swing, opening("leafless", 4, -1), point("goal", 1, -2)])

class ObstacleTests(unittest.TestCase):
  def test_obstacle_seed_streams_and_wire_order(self):
    robot = robot_fixture()
    scene = layout(annotations=[zone("west", 0, 0, 4, 4, .35), zone("east", 10, 0, 4, 4)])
    base = placement(("work_cart", 2, "west"), ("work_cart", 1, "west"))
    replies = []
    for _ in range(2):
      with World.launch() as world:
        world.configure(scene, robot, START, obstacles=base)
        msg = protocol.request("reset", seed=72, poses=START)
        first = world._transport.request(protocol.encode(msg))
        second = world._transport.request(protocol.encode(dict(msg, seed=73)))
        assert first != second
        assert protocol.decode(first)["obstacles"] != protocol.decode(second)["obstacles"]
        replies.append(first)
    assert replies[0] == replies[1]
    initial = protocol.decode(replies[0])["obstacles"]
    with World.launch() as world:
      extra = placement(("wheelchair", 1, "east"), ("work_cart", 2, "west"), ("work_cart", 1, "west"))
      world.configure(scene, robot, START, obstacles=extra)
      actual = world.request(protocol.request("reset", seed=72, poses=START))["obstacles"]
      assert list(actual) == ["wheelchair_0", "work_cart_0", "work_cart_1", "work_cart_2"]
      assert {k: actual[k] for k in initial} == initial
      assert world.step(STOP).obstacles is None

  def test_sampled_obstacles_respect_geometry_over_many_seeds(self):
    robot = robot_fixture()
    scene = constrained_map()
    start = {"r": [-2, 0, 0]}
    robot_center = Point(-2 + robot["footprint"]["center"]["x"], 0)
    options = placement(("work_cart", 3, "park"), ("iv_pole", 2, "park"))
    with World.launch() as world:
      world.configure(scene, robot, start, obstacles=options)
      for seed in range(40):
        observation = world.reset(seed, start)
        placed = []
        for obstacle in observation.obstacles.values():
          pose = obstacle.pose
          assert polygon(scene["annotations"][0]).covers(Point(*pose[:2]))
          assert -math.pi <= pose[2] < math.pi
          bound = bounds(obstacle.type, pose)
          assert not bound.intersects(box(1.98, .98, 3.82, 2.82))
          assert not bound.intersects(box(3, -1.02, 5, -.98))
          assert all(bound.distance(Point(x, y)) > .6 for x, y in ((1, -2), (3, 3), (4, 1)))
          assert all(not bound.intersects(other) for other in placed)
          for part in CATALOG[obstacle.type]["parts"]:
            shape = polygon(part, pose)
            assert not shape.intersects(polygon(scene["primitives"][0]))
            if part["z_min"] <= robot["body"]["z_max"]:
              assert shape.distance(robot_center) > robot["footprint"]["radius"]
          placed.append(bound)

  def test_configure_validation_keeps_previous_episode(self):
    robot = robot_fixture()
    scene = constrained_map()
    options = placement(("work_cart", 1, "park"))
    with World.launch() as world:
      world.configure(scene, robot, START, obstacles=options)
      world.reset(5, START)
      cases = [dict(options, observe=0), dict(options, unknown=True), dict(options, catalog=[])]
      for changes in (dict(type="missing"), dict(count=True), dict(count=-1), dict(count=1001), dict(regions=[]),
          dict(regions=["park", "park"]), dict(regions=["goal"]), dict(regions=["missing"])):
        cases.append(dict(options, placements=[dict(options["placements"][0], **changes)]))
      for changes in (dict(estimated=0), dict(size=[0, 1]), dict(z_min=1), dict(yaw=float("nan")), dict(extra=False)):
        bad = copy.deepcopy(options)
        bad["catalog"]["work_cart"]["parts"][0].update(changes)
        cases.append(bad)
      for case in cases:
        with self.assertRaisesRegex(ProtocolError, "invalid_argument"):
          world.configure(scene, robot, START, obstacles=case)
      assert world.step(STOP).step == 1

  def test_explicit_obstacle_rejection_is_atomic(self):
    robot = robot_fixture()
    cases = [
      ({"work_cart_0": [0, .5, 0]}, "explicit"),  # Wall
      ({"work_cart_0": [-5, -3, 0]}, "explicit"),  # Robot
      ({"work_cart_0": [0, -4, 0], "work_cart_1": [.4, -4, 0]}, "explicit"),  # Obstacle
      ({"work_cart_0": [2.65, 1.7, 0]}, "explicit"),  # Swing
      ({"work_cart_0": [4, -1, 0]}, "explicit"),  # Leafless threshold
      ({"work_cart_0": [1.7, -2, 0]}, "explicit"),  # Goal clearance
      ({"work_cart_0": [1, False, 0]}, "explicit"),
      ({"missing": [1, 2, 0]}, "Unknown"),
    ]
    options = placement(("work_cart", 2, "park"))
    with World.launch() as world:
      world.configure(constrained_map(), robot, START, obstacles=options)
      fixed = {"work_cart_1": [7, -3, .3]}
      first = world.reset(23, START, obstacles=fixed)
      assert first.obstacles["work_cart_1"].pose == (7, -3, .3)
      expected = world.request(protocol.request("step", step=0, actions=STOP))
      assert world.reset(23, START, obstacles=fixed).obstacles == first.obstacles
      for override, reason in cases:
        with self.subTest(override=override):
          world.reset(23, START, obstacles=fixed)
          with self.assertRaisesRegex(ProtocolError, f"invalid_argument.*{reason}"):
            world.reset(18, START, obstacles=override)
          assert world.request(protocol.request("step", step=0, actions=STOP)) == expected

  def test_overfull_zone_rejection_preserves_episode(self):
    robot = robot_fixture()
    scene = layout(annotations=[zone("tiny", 0, 0, .01, .01)])
    options = placement(("work_cart", 2, "tiny"))
    with World.launch() as world:
      world.configure(scene, robot, START, obstacles=options)
      world.reset(3, START, obstacles={"work_cart_1": [2, 0, 0]})
      with self.assertRaisesRegex(ProtocolError, "invalid_argument.*Could not place obstacle: work_cart_1"):
        world.reset(3, START)
      assert world.step(STOP).step == 1

  def test_sliding_sweep_and_full_depth_leafless_threshold(self):
    robot = robot_fixture()
    sliding = opening("sliding", 2, 0)
    sliding["motion"] = DoorCompiler().compile(sliding, dict(kind="sliding", leaves=[
      dict(hinge=[1, 0], width=1.5, closed_yaw=0, slide_offset=[3, 0])]))
    leafless = opening("leafless", 8, 0)
    scene = layout([wall("jamb_left", 6, 0, 2, 1), wall("jamb_right", 10, 0, 2, 1),
                    wall("overhead", 8, .9, .8, .3, z_min=1.1, z_max=1.2)],
                   [zone("park", 8, .9, 1, 1), sliding, leafless])
    with World.launch() as world:
      world.configure(scene, robot, START, obstacles=placement(("work_cart", 1, "park")))
      for pose in ([4, 0, 0], [8, .6, 0]):
        with self.subTest(pose=pose), self.assertRaisesRegex(ProtocolError, "Invalid explicit obstacle"):
          world.reset(10, START, obstacles={"work_cart_0": pose})
      clear = world.reset(10, START, obstacles={"work_cart_0": [8, .9, 0]})
      assert clear.obstacles["work_cart_0"].pose == (8, .9, 0)

  def test_solid_cart_collision_and_lidar(self):
    robot = robot_fixture()
    robot["footprint"]["center"] = dict(x=0, y=0)
    robot["footprint"]["radius"] = .1
    robot["lidar"]["mount"].update(x=0, y=0, z=.215, yaw=0)
    start = {"r": [-2, 0, 0]}
    scene = layout(annotations=[zone("park", 0, 0, 4, 4)])
    with World.launch() as world:
      world.configure(scene, robot, start, .1, 1, obstacles=placement(("work_cart", 1, "park")))
      # The cabinet face is at x = -0.014 - 0.728 / 2; the casters lie outside the robot's path.
      scan = world.reset(1, start, obstacles={"work_cart_0": [0, 0, 0]}).robots["r"].scan.ranges
      self.assertAlmostEqual(scan[1], 1.622, delta=.001)
      observation = world.step({"r": [25, 0]})
      assert observation.robots["r"].terminated
      self.assertAlmostEqual(observation.robots["r"].pose[0], -.478, delta=2e-6)
      assert [(e["with"], e["other"]) for e in observation.events] == [("obstacle", "work_cart_0")]

  def test_wheelchair_height_and_hollow_lidar(self):
    robot = robot_fixture()
    robot["footprint"]["center"] = dict(x=0, y=0)
    robot["footprint"]["radius"] = .04
    robot["lidar"]["mount"].update(x=0, y=0, z=.215, yaw=0)
    middle = {"r": [-2, 0, 0]}
    scene = layout(annotations=[zone("park", 0, 0, 4, 4)])
    options = placement(("wheelchair", 1, "park"))
    # Turned by -pi/2, the footrests face -x and local (x, y) maps to (y, -x).
    fixed = {"wheelchair_0": [0, 0, -math.pi/2]}
    with World.launch() as world:
      world.configure(scene, robot, middle, .1, 1, obstacles=options)
      scan = world.reset(1, middle, obstacles=fixed).robots["r"].scan.ranges
      assert math.isinf(scan[1]), "The beam passes between the wheels and under the seat"
      self.assertAlmostEqual(world.step({"r": [25, 0]}).robots["r"].pose[0], .5)
      wheel = world.reset(1, {"r": [-2, -.29, 0]}, obstacles=fixed).robots["r"].scan.ranges
      self.assertAlmostEqual(wheel[1], 1.88, delta=.001)
      # Unturned, the left wheel (x from -0.3275, y from -0.12 to 0.5) crosses the centre beam.
      turned = world.reset(1, middle, obstacles={"wheelchair_0": [0, 0, 0]}).robots["r"].scan.ranges
      self.assertAlmostEqual(turned[1], 1.6725, delta=.001)
      taller = copy.deepcopy(robot)
      taller["body"]["z_max"] = .5
      world.configure(scene, taller, middle, .1, 1, obstacles=options)
      world.reset(1, middle, obstacles=fixed)
      hit = world.step({"r": [25, 0]})
      assert hit.robots["r"].terminated
      self.assertAlmostEqual(hit.robots["r"].pose[0], -.19, delta=2e-6)
      assert [(e["with"], e["other"]) for e in hit.events] == [("obstacle", "wheelchair_0")]

  def test_pedestrians_spawn_and_route_around_obstacles(self):
    robot = robot_fixture()
    scene = layout([wall("north", 0, 2.2, 12, .2), wall("south", 0, -2.2, 12, .2)],
      [zone("parking", 0, 0, 1, 1), zone("spawn", -2, 0, 6, 3), point("west", -4, 0), point("east", 4, 0)])
    options = placement(("hospital_bed", 1, "parking"))
    fixed = {"hospital_bed_0": [0, 0, .5]}
    parts = [polygon(p, fixed["hospital_bed_0"]) for p in CATALOG["hospital_bed"]["parts"]]
    with World.launch() as world:
      world.configure(scene, robot, START, .1, 1, obstacles=options,
                      pedestrians=dict(count=8, spawn_regions=["spawn"], observe=True))
      observation = world.reset(94, START, obstacles=fixed)
      stopped = 0
      all_stopped = []
      for i in range(3001):
        if i:
          observation = world.step(STOP)
        for person in observation.pedestrians.values():
          center = Point(*person.pose[:2])
          assert all(part.distance(center) >= .25 - 1e-6 for part in parts), (i, person.pose)
        moving = any(math.hypot(*person.velocity) > .05 for person in observation.pedestrians.values())
        stopped = 0 if moving or not i else stopped + 1
        if stopped == 100:
          all_stopped.append((i - 99, i))
      assert not all_stopped, f"Entire crowd stopped for 10 seconds: {all_stopped}"

  def test_zero_obstacles_keeps_reply_bytes(self):
    robot = robot_fixture()
    scene = layout(annotations=[zone("park", 0, 0, 4, 4)])
    replies = []
    for options in (None, placement(("work_cart", 0, "park"))):
      with World.launch() as world:
        replies.append([world.configure(scene, robot, START, obstacles=options)])
        for request in (protocol.request("reset", seed=7, poses=START), protocol.request("step", step=0, actions=STOP)):
          replies[-1].append(world._transport.request(protocol.encode(request)))
    assert replies[0] == replies[1]
