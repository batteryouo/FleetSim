import math
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

from env.protocol import ProtocolError
from env.obstacles import load_catalog
from env.world import SIM_DIR, World
from tools.m3_fixtures import compiled, robot_spec, wall


class LidarCapacityTests(unittest.TestCase):
  def setUp(self):
    directory = tempfile.TemporaryDirectory(prefix="cadence-lidar-capacity-")
    self.addCleanup(directory.cleanup)
    self.directory = Path(directory.name)
    self.robot = robot_spec()
    self.robot["lidar"].update(beam_count=3, angle_min=-math.pi / 2, angle_max=math.pi / 2)
    self.poses = {"r": [0.0, 0.0, 0.0]}

  def test_lidar_and_sweep_see_last_box_on_large_map(self):
    posts = [wall(f"post_{x}_{y}", x * 2, 20 + y * 2, 0.2, 0.2)
             for y in range(111) for x in range(110)]
    posts.extend(wall(f"cluster_{i}", 0.1 + i * 0.05, 12.1, 0.02, 0.02) for i in range(70))
    posts.append(wall("last_wall", 231.2, 0.0, 0.02, 1.0))
    last_tile_pose = {"r": [230.0, 0.0, 0.0]}
    layout = compiled(self.directory, posts, "large_posts")
    self.robot.update(max_linear_velocity=30.0, max_linear_acceleration=1e6)
    with World.launch() as world:
      world.configure(layout, self.robot, last_tile_pose, 0.1, 1)
      reset = world.reset(1, last_tile_pose)
      self.assertAlmostEqual(reset.robots["r"].scan.ranges[1], 0.99, delta=1e-5)
      result = world.step({"r": [20.0, 0.0]})
      self.assertTrue(result.robots["r"].terminated)
      self.assertEqual([(event["with"], event["other"]) for event in result.events],
                       [("map", "last_wall")])
      self.assertNotIn("Failed to create underlying Jolt Physics body", world.process.log())

  def test_capacity_error_keeps_previous_episode(self):
    project = self.directory / "sim"
    project.mkdir()
    for part in ("bridge", "native", "robots", "sensors", "transport", "world"):
      shutil.copytree(SIM_DIR / part, project / part)
    settings = (SIM_DIR / "project.godot").read_text(encoding="utf-8")
    (project / "project.godot").write_text(settings.replace("[physics]", "[physics]\n\n"
      "jolt_physics_3d/limits/max_bodies=8"), encoding="utf-8")
    previous = compiled(self.directory, [wall("near", 1.2, 0, 0.02, 1)], "near_wall")
    at_limit = compiled(self.directory, [wall(f"limit_{x}", 16 * x, 20, 0.2, 0.2)
                                         for x in range(6)], "at_limit")
    oversized = compiled(self.directory, [wall(f"spread_{x}", 16 * x, 20, 0.2, 0.2)
                                          for x in range(8)], "spread")
    with patch("env.world.SIM_DIR", project):
      world = World.launch()
    with world:
      world.configure(at_limit, self.robot, self.poses)
      world.configure(previous, self.robot, self.poses)
      world.reset(2, self.poses)
      cases = [(oversized, self.poses, "Jolt bodies.*max_bodies"),
               (previous, {f"r{i}": [] for i in range(8)}, "Jolt bodies.*max_bodies"),
               (compiled(self.directory, [wall("normal", 1.2, 0, 0.02, 1),
                                          wall("underflow", 2, 0, 1e-60, 1)], "underflow"),
                self.poses, "physics precision")]
      for layout, robots, message in cases:
        with self.subTest(message=message):
          with self.assertRaisesRegex(ProtocolError, message) as error:
            world.configure(layout, self.robot, robots)
          self.assertEqual(error.exception.code, "invalid_argument")
      observation = world.step({"r": [0.0, 0.0]})
      self.assertEqual(observation.step, 1)
      self.assertAlmostEqual(observation.robots["r"].scan.ranges[1], 0.99, delta=1e-5)

  def test_compound_obstacles_use_one_body_each(self):
    project = self.directory / "sim"
    project.mkdir()
    for part in ("bridge", "native", "robots", "sensors", "transport", "world"):
      shutil.copytree(SIM_DIR / part, project / part)
    settings = (SIM_DIR / "project.godot").read_text(encoding="utf-8")
    (project / "project.godot").write_text(settings.replace("[physics]", "[physics]\n\n"
      "jolt_physics_3d/limits/max_bodies=8"), encoding="utf-8")
    scene = compiled(self.directory, [wall("wall", 1.2, 0, .02, 1)], "near_wall")
    scene["annotations"].append(dict(kind="zone", id="park", center=[5, 5], size=[5, 5], yaw=0))
    catalog = load_catalog(SIM_DIR.parent / "spec/obstacles/catalog.yaml")
    options = dict(catalog=catalog, placements=[dict(type="work_cart", count=5, regions=["park"])])
    with patch("env.world.SIM_DIR", project):
      world = World.launch()
    with world:
      world.configure(scene, self.robot, self.poses, obstacles=options)
      world.reset(2, self.poses)
      options["placements"][0]["count"] = 6
      with self.assertRaisesRegex(ProtocolError, r"9 Jolt bodies \(6 obstacles\).*max_bodies"):
        world.configure(scene, self.robot, self.poses, obstacles=options)
      self.assertEqual(world.step({"r": [0, 0]}).step, 1)
