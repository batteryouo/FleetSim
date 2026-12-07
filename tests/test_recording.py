"""Episode recording transparency, determinism, incident index, reader and re-simulation tests."""
import math
from pathlib import Path
import tempfile
import unittest

import yaml

from assets.build import compile_map
from env import EpisodeRecorder, World, list_episodes, load_episode, protocol
from env.recording import observed_configure
from test_milestone8 import fixture
from test_milestone9 import placement, zone
from tools.m3_fixtures import robot_spec
from tools.resimulate import resimulate

HALF_PI = math.pi / 2
STOP = {"r": [0, 0]}
CROWD = dict(count=2, spawn_regions=["spawn"], goals=["goal"])

class RecordingTests(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.folder = Path(temp.name)
    self.robot = robot_spec()
    self.robot.update(max_linear_velocity=40, max_linear_acceleration=1e6)
    self.robot["lidar"].update(beam_count=3, angle_min=-HALF_PI, angle_max=HALF_PI)
    path = self.folder / "source.yaml"
    path.write_text(yaml.safe_dump(fixture()), encoding="utf-8")
    self.map = compile_map(path)
    self.map["annotations"].append(dict(kind="zone", label="Spawn", id="spawn", center=[-3, 0], size=[1, 1], yaw=0))
  def world(self, recorder=None, pedestrians=CROWD, obstacles=None):
    world = World.launch(recorder=recorder)
    self.addCleanup(world.close)
    world.configure(self.map, self.robot, ["r"], .1, 1, pedestrians=pedestrians, obstacles=obstacles)
    return world
  def crowd_episode(self, world, steps=40):
    observations = [world.reset(2, {"r": [-4, -2, 0]})]
    for index in range(steps):
      observations.append(world.step({"r": [.3, .1]}, {"gate": "open"} if index == 5 else None))
    return observations
  def recorder(self, name, **options):
    return EpisodeRecorder(self.folder / name, **options)
  def test_recording_is_transparent(self):
    plain = self.crowd_episode(self.world())
    recorder = self.recorder("run")
    recorded = self.crowd_episode(self.world(recorder))
    for a, b in zip(plain, recorded):
      self.assertIsNone(b.pedestrians)
      self.assertEqual((a.step, a.time, a.events, a.doors), (b.step, b.time, b.events, b.doors))
      for robot in a.robots:
        x, y = a.robots[robot], b.robots[robot]
        self.assertEqual((x.pose, x.velocity, x.terminated), (y.pose, y.velocity, y.terminated))
        self.assertEqual(x.scan.ranges.tobytes(), y.scan.ranges.tobytes())
    raw = recorded[-1].step
    reply = self.world(recorder).request(protocol.request("reset", seed=2, poses={"r": [-4, -2, 0]}))
    self.assertNotIn("pedestrians", reply)
    recorder.close()
    episode = load_episode(self.folder / "run" / "episodes" / "000001.msgpack")
    self.assertEqual(len(episode.frames), raw + 1)
    self.assertEqual(len(episode.frames[3]["pedestrians"]), 2)
    self.assertFalse(episode.config["pedestrians"].get("observe", False))
    self.assertEqual(episode.frames[6]["door_commands"], {"gate": "open"})
    self.assertNotIn("actions", episode.frames[0])
    self.assertNotIn("scan", episode.frames[1]["robots"]["r"])
  def test_observed_pedestrians_stay_visible(self):
    world = self.world(self.recorder("run"), dict(CROWD, observe=True))
    self.assertEqual(len(world.reset(2, {"r": [-4, -2, 0]}).pedestrians), 2)
  def test_episode_bytes_are_deterministic(self):
    files = []
    for name in ("a", "b"):
      world = self.world(self.recorder(name))
      self.crowd_episode(world, 20)
      world.close()
      files.append((self.folder / name / "episodes" / "000001.msgpack").read_bytes())
    self.assertEqual(files[0], files[1])
  def test_incident_index(self):
    recorder = self.recorder("run", include_scans=True)
    world = self.world(recorder, None)
    world.reset(1, {"r": [-1.5, 0, 0]})
    world.step({"r": [30, 0]})
    world.reset(2, {"r": [.85, 0, 0]}, {"gate": "open"})
    world.step(STOP, {"gate": "close"})
    recorder.mark("stuck", robot="r", reason="test")
    world.step(STOP, {"gate": "open"})
    world.close()
    first, second = list_episodes(self.folder / "run")
    self.assertEqual([(e["kind"], e["step"], e["robot"]) for e in first["events"]],
      [("collision", 1, "r"), ("termination", 1, "r")])
    self.assertEqual(first["events"][0]["detail"], {"with": "door", "other": "gate"})
    self.assertEqual(first["terminated"], ["r"])
    self.assertEqual([(e["kind"], e["step"]) for e in second["events"]],
      [("door_blocked", 1), ("mark", 1), ("door_unblocked", 2)])
    self.assertEqual(second["events"][1]["detail"], {"label": "stuck", "data": {"reason": "test"}})
    self.assertEqual(len(load_episode(second["path"]).frames[0]["robots"]["r"]["scan"]["ranges"]), 24)
    self.assertEqual([i["seed"] for i in list_episodes(self.folder / "run", ["door_blocked"])], [2])
  def test_keep_incidents_drops_clean_episodes(self):
    recorder = self.recorder("run", keep="incidents")
    world = self.world(recorder, None)
    world.reset(1, {"r": [-1.5, 0, 0]})
    world.step(STOP)
    world.reset(1, {"r": [-1.5, 0, 0]})
    world.step({"r": [30, 0]})
    world.close()
    self.assertEqual([path.name for path in sorted((self.folder / "run" / "episodes").iterdir())],
      ["000002.json", "000002.msgpack"])
  def test_reader_tolerates_truncation(self):
    world = self.world(self.recorder("run"))
    self.crowd_episode(world, 10)
    world.close()
    path = self.folder / "run" / "episodes" / "000001.msgpack"
    complete = load_episode(path)
    path.write_bytes(path.read_bytes()[:-5])
    path.with_suffix(".json").unlink()
    truncated = load_episode(path)
    self.assertEqual(truncated.frames, complete.frames[:-1])
    self.assertEqual(truncated.index["steps"], 9)
    self.assertEqual(truncated.index["frames_bytes"], path.stat().st_size)
  def test_reused_request_objects_are_snapshotted(self):
    recorder = self.recorder("run")
    world = self.world(recorder, None)
    world.reset(1, {"r": [-1.5, 0, 0]})
    actions = {"r": [.1, 0]}
    world.request(protocol.request("step", step=0, actions=actions))
    actions["r"][0] = .2
    world.request(protocol.request("step", step=1, actions=actions))
    world.close()
    frames = load_episode(self.folder / "run" / "episodes" / "000001.msgpack").frames
    self.assertEqual([frame["actions"]["r"][0] for frame in frames[1:]], [.1, .2])
  def test_only_valid_observe_values_are_rewritten(self):
    for kind in ("pedestrians", "obstacles"):
      for options in ({}, {"observe": False}):
        message = {"type": "configure", kind: options}
        self.assertIs(observed_configure(message)[kind]["observe"], True)
      for options in ({"observe": 0}, {"observe": None}, {"observe": ""}, [], None):
        message = {"type": "configure", kind: options}
        self.assertIs(observed_configure(message), message)
  def test_hidden_obstacle_poses_are_stored_and_resimulated(self):
    self.map["annotations"].append(zone("park", -3, 2, 2, 2))
    config = placement(("work_cart", 2, "park"), observe=False)
    world = self.world(self.recorder("obstacles", include_scans=True), obstacles=config)
    explicit = {"work_cart_1": [-4, 2, .2]}
    self.assertIsNone(world.reset(18, {"r": [-4, -2, 0]}, obstacles=explicit).obstacles)
    self.assertIsNone(world.step(STOP).obstacles)
    world.close()
    path = self.folder / "obstacles" / "episodes" / "000001.msgpack"
    episode = load_episode(path)
    self.assertEqual(episode.header["format_version"], 3)
    self.assertIsNone(episode.config["noise"])
    self.assertEqual(episode.header["obstacles"], explicit)
    self.assertEqual(episode.frames[0]["obstacles"]["work_cart_1"]["pose"], explicit["work_cart_1"])
    self.assertIn("work_cart_0", episode.frames[0]["obstacles"])
    self.assertNotIn("obstacles", episode.frames[1])
    self.assertIsNone(resimulate(path))
    episode.frames[0]["obstacles"]["work_cart_0"]["pose"][2] += .1
    path.write_bytes(b"".join(protocol.encode(item) for item in [episode.header, *episode.frames]))
    self.assertTrue(resimulate(path)["field"].startswith("obstacles.work_cart_0.pose"))
  def test_legacy_episodes_still_load_and_resimulate(self):
    world = self.world(self.recorder("legacy"))
    self.crowd_episode(world, 3)
    world.close()
    path = self.folder / "legacy" / "episodes" / "000001.msgpack"
    episode = load_episode(path)
    config = path.parent.parent / "configs" / f"{episode.header['config']}.msgpack"
    path.with_suffix(".json").unlink()
    original = {key: value for key, value in episode.config.items() if key != "noise"}
    for version, wire in ((1, 4), (2, 5)):
      with self.subTest(version=version):
        config.write_bytes(protocol.encode(dict(original, protocol=wire)))
        header = dict(episode.header, format_version=version, protocol=wire)
        path.write_bytes(b"".join(protocol.encode(item) for item in [header, *episode.frames]))
        self.assertEqual(load_episode(path).index["format_version"], version)
        self.assertEqual(list(load_episode(path).sensed()), [{}] * len(episode.frames))
        self.assertIsNone(resimulate(path))
  def test_mark_and_keep_validation(self):
    with self.assertRaises(ValueError):
      self.recorder("bad", keep="some")
    with self.assertRaises(RuntimeError):
      self.recorder("run").mark("stuck")
  def test_resimulation(self):
    world = self.world(self.recorder("run"))
    self.crowd_episode(world, 30)
    world.close()
    path = self.folder / "run" / "episodes" / "000001.msgpack"
    self.assertIsNone(resimulate(path))
    episode = load_episode(path)
    episode.frames[12]["actions"] = {"r": [.3, -.1]}
    path.write_bytes(b"".join(protocol.encode(item) for item in [episode.header, *episode.frames]))
    divergence = resimulate(path)
    self.assertEqual(divergence["step"], 12)
    self.assertTrue(divergence["field"].startswith("robots.r.pose"), divergence)
  def test_resimulation_with_scans(self):
    world = self.world(self.recorder("run", include_scans=True))
    self.crowd_episode(world, 10)
    world.close()
    self.assertIsNone(resimulate(self.folder / "run" / "episodes" / "000001.msgpack"))

if __name__ == "__main__":
  unittest.main()
