"""Sensor model golden vectors, geometry, statistics and World integration."""
import copy
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

from env import EpisodeRecorder, Observation, ProtocolError, RobotObservation, Scan, World, load_episode, protocol
from env.noise import NoiseModel, _normal, _uniform, load_noise, mix64
from tools.m3_fixtures import robot_spec, wall
from tools.resimulate import resimulate

SPEC = Path(__file__).resolve().parents[1] / "spec/noise/a100.yaml"
DEFAULT = load_noise(SPEC)

def config(**changes):
  spec = copy.deepcopy(DEFAULT)
  for group, values in changes.items():
    spec[group].update(values)
  return spec
def zero(**changes):
  spec = config()
  for group in ("lidar", "odometry"):
    spec[group] = dict.fromkeys(spec[group], 0.0)
  for group, values in changes.items():
    spec[group].update(values)
  return spec
def scan(ranges=(1., 2., 3.), limits=(.1, 20.)):
  return Scan(-.2, .2, .2, *limits, np.asarray(ranges, dtype=np.float64))
def frame(step, poses, ranges=None, seed=7):
  robots = {key: RobotObservation(pose, (.3, .5), False, scan() if ranges is None else ranges)
            for key, pose in poses.items()}
  return Observation(seed, step, step * .1, robots, [])

class NoiseTests(unittest.TestCase):
  def test_load_strict_noise_spec(self):
    self.assertEqual(DEFAULT["lidar"]["range_stddev"], .01)
    self.assertEqual(DEFAULT["lidar"]["resolution"], .01)
    wrong = []
    for group, changes in [("lidar", dict(unknown=1)), ("lidar", dict(resolution=-.1)),
        ("lidar", dict(range_stddev=float("nan"))), ("lidar", dict(range_stddev=True)),
        ("lidar", dict(dropout_probability=1)), ("lidar", dict(dropout_probability=-.1)),
        ("odometry", dict(angular_scale_stddev=float("inf"))), ("odometry", dict(rotation_stddev_per_meter=-1))]:
      wrong.append(config(**{group: changes}))
    missing = config()
    del missing["odometry"]["linear_scale_stddev"]
    wrong += [missing, dict(DEFAULT, unexpected=1), dict(DEFAULT, version=2), dict(DEFAULT, version=True),
              dict(DEFAULT, provisional=["lidar.typo"]), dict(DEFAULT, provisional=["lidar.resolution"] * 2),
              dict(DEFAULT, provisional=["odometry.angular_scale_stddev.extra"])]
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "noise.yaml"
      invalid = [yaml.safe_dump(spec) for spec in wrong]
      invalid += [SPEC.read_text(encoding="utf-8") + "version: 1\n", "lidar: [\n",
                  SPEC.read_text(encoding="utf-8").replace("  resolution: 0.01", "  resolution: 0.01\n  resolution: 0.01")]
      for source in invalid:
        with self.subTest(source=source), self.assertRaises(ValueError):
          path.write_text(source, encoding="utf-8")
          load_noise(path)

  def test_random_golden_vectors(self):
    self.assertEqual(mix64(np.array([0, 1, 0x9E3779B97F4A7C15, 2**64-1], dtype=np.uint64)).tolist(),
      [0x0000000000000000, 0x5692161D100B05E5, 0xE220A8397B1DCDAF, 0xB4D055FCF2CBBD7B])
    vectors = [
      (7, "r0", "lidar_range", 0,
       [0.16984526637966546, 0.5339403516984322, 0.09218393068728015, 0.3559706213158432],
       [-0.5963312402156807, -0.27167288108989535]),
      (123, "r1", "odometry", 3,
       [0.10541449672465142, 0.3832763091157666, 0.67477482416258, 0.06048464222923333],
       [-0.35065557105938344, 1.3918852025108308]),
      (123, "R", "lidar_dropout", 2**32 + 9,
       [0.16356644822446043, 0.7746986653060657, 0.301404147724882, 0.3087560927108668],
       [0.09237925886516557, -0.3056278009477932]),
    ]
    for seed, robot_id, channel, step, uniform, normal in vectors:
      args = seed, robot_id, channel, step
      np.testing.assert_array_equal(_uniform(*args, np.arange(4)), uniform)
      np.testing.assert_allclose(_normal(*args, np.arange(2)), normal, atol=5e-16, rtol=0)

  def test_zero_noise_and_read_only_ranges(self):
    model = NoiseModel(zero(), .1)
    truth = scan((-0., .2, 20., math.inf, -math.inf))
    for step, pose in enumerate([(1, 2, 2.8), (1.1, 1.92, -2.8), (-2, .3, 1.4), (5, 6, .1)]):
      observation = frame(step, {"r": pose}, truth)
      result = (model.reset if step == 0 else model.step)(observation)["r"]
      self.assertEqual(result.scan.ranges.tobytes(), truth.ranges.tobytes())
      self.assertFalse(result.scan.ranges.flags.writeable)
      np.testing.assert_allclose(result.odometry.pose, pose, atol=1e-12, rtol=0)

  def test_streams_are_independent_of_robot_set_and_order(self):
    initial = ((0, 0, .2), (1, 2, .7))
    output = []
    for ids in (("r0",), ("r0", "r1"), ("r1", "r0")):
      model = NoiseModel(DEFAULT, .1)
      result = model.reset(frame(0, dict.fromkeys(ids, initial[0])))
      step = model.step(frame(1, dict.fromkeys(ids, initial[1])))
      output.append((result["r0"].scan.ranges.tobytes(), step["r0"].scan.ranges.tobytes(), step["r0"].odometry))
    self.assertEqual(output[0], output[1])
    self.assertEqual(output[1], output[2])
    self.assertNotEqual(output[0][0], output[0][1])
    for robot_id, seed in (("r1", 7), ("r0", 8)):
      other = NoiseModel(DEFAULT, .1).reset(frame(0, {robot_id: initial[0]}, seed=seed))
      self.assertNotEqual(other[robot_id].scan.ranges.tobytes(), output[0][0])

  def test_lidar_noise_statistics(self):
    truth = scan(np.repeat([1., 8.], 40_000), limits=(0., 100.))
    model = NoiseModel(zero(lidar=dict(range_stddev=.04, range_stddev_per_meter=.02, dropout_probability=.15)), .1)
    ranges = model.reset(frame(0, {"r": (0, 0, 0)}, truth))["r"].scan.ranges
    for distance, values in zip((1., 8.), np.split(ranges, 2)):
      finite = np.isfinite(values)
      self.assertAlmostEqual((~finite).mean(), .15, delta=.006)
      error = values[finite] - distance
      self.assertAlmostEqual(error.mean(), 0, delta=.003)
      self.assertAlmostEqual(error.std(), .04 + .02 * distance, delta=.004)

  def test_lidar_infinities_quantization_range_limits_and_metadata(self):
    truth = scan((-math.inf, .11, .28, 1.09, math.inf), limits=(.11, 1.09))
    model = NoiseModel(zero(lidar=dict(resolution=.1)), .1)
    result = model.reset(frame(0, {"r": (0, 0, 0)}, truth))["r"].scan
    np.testing.assert_allclose(result.ranges, [-math.inf, -math.inf, .3, math.inf, math.inf], atol=1e-15)
    self.assertEqual((result.angle_min, result.angle_max, result.angle_increment, result.range_min, result.range_max),
                     (-.2, .2, .2, .11, 1.09))
    self.assertEqual(truth.ranges.tolist(), [-math.inf, .11, .28, 1.09, math.inf])
    with self.assertRaises(ValueError):
      result.ranges.setflags(write=True)
    dropout = NoiseModel(zero(lidar=dict(dropout_probability=.9)), .1)
    dropped = dropout.reset(frame(0, {"r": (0, 0, 0)}, truth))["r"].scan.ranges
    self.assertTrue(np.isneginf(dropped[0]))
    self.assertTrue(np.isposinf(dropped[-1]))
    self.assertEqual(dropped[1], .11)
    self.assertTrue(np.isposinf(dropped[2]))

  def test_odometry_bias_accumulates_linearly_and_reverse_is_negative(self):
    model = NoiseModel(zero(odometry=dict(linear_scale_stddev=.1)), .1)
    model.reset(frame(0, {"r": (0, 0, 0)}))
    distances = []
    for step in range(1, 5):
      odom = model.step(frame(step, {"r": (step, 0, 0)}))["r"].odometry
      distances.append(odom.pose[0])
    self.assertNotAlmostEqual(distances[0], 1)
    np.testing.assert_allclose(distances, distances[0] * np.arange(1, 5), atol=1e-12)
    reverse = model.step(frame(5, {"r": (3, 0, 0)}))["r"].odometry
    self.assertAlmostEqual(reverse.velocity[0], -distances[0] / .1)
    self.assertAlmostEqual(reverse.pose[0], distances[2])

  def test_turn_in_place_stationary_and_yaw_wrap(self):
    model = NoiseModel(zero(odometry=dict(translation_stddev_per_radian=5, angular_scale_stddev=.2)), .1)
    start = (1., 2., math.pi - .05)
    end = (1., 2., -math.pi + .05)
    model.reset(frame(0, {"r": start}))
    result = model.step(frame(1, {"r": end}))["r"].odometry
    self.assertEqual(result.pose[:2], start[:2])
    self.assertEqual(result.velocity[0], 0)
    self.assertLess(result.pose[2], 0)
    self.assertGreater(result.velocity[1], 0)
    self.assertNotAlmostEqual(result.velocity[1], 1)
    for step in range(2, 7):
      stationary = model.step(frame(step, {"r": end}))["r"].odometry
      self.assertEqual(stationary.pose, result.pose)
      self.assertEqual(stationary.velocity, (0, 0))
    model = NoiseModel(zero(), .1)
    model.reset(frame(0, {"r": (1, 2, 0)}))
    self.assertEqual(model.step(frame(1, {"r": (1, 2, -math.pi)}))["r"].odometry.pose[2], math.pi)

  def test_odometry_uses_normal_terms_in_each_motion_channel(self):
    model = NoiseModel(zero(odometry=dict(translation_stddev_per_meter=.2, translation_stddev_per_radian=.3,
                                         rotation_stddev_per_meter=.4, rotation_stddev_per_radian=.5)), .1)
    model.reset(frame(0, {"r": (1, 3, math.pi / 2)}))
    sensed = model.step(frame(1, {"r": (.5, 5., math.pi / 2 + .2)}))["r"].odometry
    trans = math.hypot(2., .5)
    nt, nr = _normal(7, "r", "odometry", 1, np.arange(2))
    scale = 1 + (.2 * trans + .3 * .2) * nt / trans
    turn = .2 + (.4 * trans + .5 * .2) * nr
    np.testing.assert_allclose(sensed.pose, [1-.5*scale, 3+2*scale, math.pi/2+turn], atol=1e-12, rtol=0)
    np.testing.assert_allclose(sensed.velocity, [scale*trans/.1, turn/.1], atol=1e-12, rtol=0)

class NoiseIntegrationTests(unittest.TestCase):
  def fixtures(self):
    scene = dict(version=2, id="sensor_test", frame="rep103", annotations=[],
                 primitives=[dict(wall("wall", 1.5, 0, .1, 4), type="box")])
    robot = robot_spec()
    robot["lidar"].update(beam_count=7, angle_min=-.2, angle_max=.2)
    return scene, robot
  def assert_sensed_equal(self, a, b):
    self.assertEqual(a.scan.ranges.tobytes(), b.scan.ranges.tobytes())
    self.assertEqual(a.odometry, b.odometry)

  def test_world_wire_transparency_and_failed_configure(self):
    scene, robot = self.fixtures()
    poses, actions = {"r": [0, 0, 0]}, {"r": [.5, .1]}
    with World.launch() as world:
      cfg = world.configure(scene, robot, poses, .02, 5, noise=DEFAULT)
      true_cfg = world.configure(scene, robot, poses, .02, 5)
      self.assertEqual(cfg, true_cfg)
      plain = world.reset(42, poses)
      self.assertIsNone(plain.robots["r"].sensed)
      self.assertIsNone(world.step(actions).robots["r"].sensed)
      reset = protocol.request("reset", seed=42, poses=poses)
      step = protocol.request("step", step=0, actions=actions)
      expected = [protocol.encode(world.request(message)) for message in (reset, step)]
      noise = copy.deepcopy(DEFAULT)
      world.configure(scene, robot, poses, .02, 5, noise=noise)
      noise["lidar"]["range_stddev"] = 4.
      actual = [protocol.encode(world.request(message)) for message in (reset, step)]
      self.assertEqual(actual, expected)
      oracle = NoiseModel(DEFAULT, .1)
      oracle.reset(protocol.observation(protocol.decode(expected[0])))
      first = oracle.step(protocol.observation(protocol.decode(expected[1])))
      with self.assertRaises(ProtocolError):
        world.configure(dict(scene, frame="bad"), robot, poses, noise=zero())
      with self.assertRaises(ValueError):
        world.configure(scene, robot, poses, noise={"version": 4})
      next_obs = world.step(actions)
      self.assertEqual(next_obs.step, 2)
      self.assertNotEqual(next_obs.robots["r"].sensed.odometry.pose, first["r"].odometry.pose)
      self.assert_sensed_equal(next_obs.robots["r"].sensed, oracle.step(next_obs)["r"])
      again = world.reset(42, poses)
      self.assertNotEqual(again.robots["r"].sensed.scan.ranges.tobytes(), plain.robots["r"].scan.ranges.tobytes())
      self.assertEqual(again.robots["r"].scan.ranges.tobytes(), plain.robots["r"].scan.ranges.tobytes())
      self.assertEqual(again.robots["r"].sensed.odometry.pose, again.robots["r"].pose)

  def test_recording_reconstructs_sensed_data_including_termination(self):
    scene, robot = self.fixtures()
    poses, actions = {"r": [0, 0, 0]}, {"r": [1, 0]}
    with tempfile.TemporaryDirectory() as directory:
      recorder = EpisodeRecorder(directory)
      with World.launch(recorder=recorder) as world:
        world.configure(scene, robot, poses, noise=DEFAULT)
        observation = world.reset(82, poses)
        online = [observation.robots["r"].sensed]
        while world.active_robots:
          observation = world.step(actions)
          online.append(observation.robots["r"].sensed)
          self.assertLess(len(online), 100)
        self.assertTrue(observation.robots["r"].terminated)
      path = Path(directory) / "episodes/000001.msgpack"
      episode = load_episode(path)
      self.assertEqual(episode.header["format_version"], 3)
      self.assertEqual(episode.config["noise"], DEFAULT)
      self.assertTrue(all("sensed" not in step["robots"]["r"] for step in episode.frames))
      recorded = list(episode.sensed())
      self.assertEqual(len(recorded), len(online))
      for sensed, actual in zip(recorded, online):
        self.assert_sensed_equal(sensed["r"], actual)
      self.assertIsNone(resimulate(path))
