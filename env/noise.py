"""Deterministic client-side lidar and odometry noise."""
from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import yaml

from assets.build import UniqueKeyLoader
from env.protocol import Observation, Odometry, Scan, SensedObservation

GOLDEN = 0x9E3779B97F4A7C15
_MASK = (1 << 64) - 1
_LIDAR = ("range_stddev", "range_stddev_per_meter", "resolution", "dropout_probability")
_ODOMETRY = ("linear_scale_stddev", "angular_scale_stddev", "translation_stddev_per_meter",
             "translation_stddev_per_radian", "rotation_stddev_per_meter", "rotation_stddev_per_radian")

def _fields(value, keys, path):
  if not isinstance(value, dict) or value.keys() != set(keys):
    raise ValueError(f"{path} must have exactly these fields: {', '.join(keys)}")
def _validate(config):
  _fields(config, ("version", "lidar", "odometry", "provisional"), "noise")
  if type(config["version"]) is not int or config["version"] != 1:
    raise ValueError("Unsupported noise version")
  result = {"version": 1}
  for channel, names in (("lidar", _LIDAR), ("odometry", _ODOMETRY)):
    values = config[channel]
    _fields(values, names, channel)
    result[channel] = {}
    for name in names:
      value = values[name]
      try:
        number = float(value) if type(value) in (int, float) else math.nan
      except OverflowError:
        number = math.inf
      if not math.isfinite(number) or number < 0 or (name == "dropout_probability" and number >= 1):
        raise ValueError(f"Invalid noise value: {channel}.{name}")
      result[channel][name] = number
  provisional = config["provisional"]
  if not isinstance(provisional, list) or not all(isinstance(path, str) for path in provisional):
    raise ValueError("provisional must be a list of field paths")
  if len(set(provisional)) != len(provisional):
    raise ValueError("provisional paths must be unique")
  for path in provisional:
    value = config
    for key in path.split("."):
      if not isinstance(value, dict) or key not in value:
        raise ValueError(f"Unknown provisional field: {path}")
      value = value[key]
  return {**result, "provisional": list(provisional)}

def load_noise(path) -> dict:
  """Loads a strict noise YAML spec or raises ValueError for invalid content."""
  try:
    config = yaml.load(Path(path).read_text(encoding="utf-8"), Loader=UniqueKeyLoader)
  except yaml.YAMLError as error:
    raise ValueError(f"Invalid noise YAML: {error}") from error
  return _validate(config)

def mix64(values):
  """Applies the SplitMix64 finalizer elementwise to unsigned 64-bit values."""
  values = np.asarray(values, dtype=np.uint64)
  with np.errstate(over="ignore"):
    values = (values ^ (values >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
    values = (values ^ (values >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
  return values ^ (values >> np.uint64(31))
def _fnv1a(text):
  value = 0xCBF29CE484222325
  for byte in text.encode("utf-8"):
    value = ((value ^ byte) * 0x100000001B3) & _MASK
  return value
def _uniform(seed, robot_id, channel, step, indices):
  base = np.uint64(seed ^ _fnv1a(f"{robot_id}/{channel}"))
  counter = np.uint64((step << 32) & _MASK) + np.asarray(indices, dtype=np.uint64)
  with np.errstate(over="ignore"):
    bits = mix64(base + np.uint64(GOLDEN) * (counter + np.uint64(1)))
  return (bits >> np.uint64(11)).astype(np.float64) * 2**-53
def _normal(seed, robot_id, channel, step, indices):
  pair = 2 * indices
  u1 = _uniform(seed, robot_id, channel, step, pair)
  u2 = _uniform(seed, robot_id, channel, step, pair + 1)
  return np.sqrt(-2 * np.log1p(-u1)) * np.cos(math.tau * u2)
def _yaw(angle):
  angle = math.remainder(angle, math.tau)
  return math.pi if angle == -math.pi else angle

class NoiseModel:
  """Derives sensed scans and incremental odometry from consecutive true observations."""
  def __init__(self, config, control_period):
    self._config = _validate(config)
    if not math.isfinite(control_period) or control_period <= 0:
      raise ValueError("control_period must be finite and positive")
    self._period = control_period
    self._state = {}

  def _scan(self, scan: Scan, seed, robot_id, step) -> Scan:
    options = self._config["lidar"]
    if not any(options.values()):
      if not scan.ranges.flags.writeable:
        return scan
      return replace(scan, ranges=np.frombuffer(scan.ranges.tobytes(), dtype=scan.ranges.dtype))
    ranges = scan.ranges.copy()
    indices = np.flatnonzero(np.isfinite(ranges))
    if options["dropout_probability"]:
      dropped = _uniform(seed, robot_id, "lidar_dropout", step, indices) < options["dropout_probability"]
      ranges[indices[dropped]] = math.inf
      indices = indices[~dropped]
    true = ranges[indices]
    sigma = options["range_stddev"] + options["range_stddev_per_meter"] * true
    noisy = true + sigma * _normal(seed, robot_id, "lidar_range", step, indices)
    if resolution := options["resolution"]:
      with np.errstate(over="ignore"):
        multiples = noisy / resolution
      # If the ratio overflows, quantization is finer than the precision of the range.
      finite = np.isfinite(multiples)
      noisy[finite] = np.rint(multiples[finite]) * resolution
    noisy[noisy > scan.range_max] = math.inf
    noisy[noisy < scan.range_min] = -math.inf
    ranges[indices] = noisy
    return replace(scan, ranges=np.frombuffer(ranges.tobytes(), dtype=ranges.dtype))

  def reset(self, observation: Observation) -> dict[str, SensedObservation]:
    """Starts odometry at each true reset pose and returns the sensed reset data."""
    self._state = {}
    sensed = {}
    options = self._config["odometry"]
    for robot_id, robot in observation.robots.items():
      bias = _normal(observation.seed, robot_id, "odometry_bias", 0, np.arange(2))
      linear = options["linear_scale_stddev"] * float(bias[0])
      angular = options["angular_scale_stddev"] * float(bias[1])
      self._state[robot_id] = robot.pose, robot.pose, linear, angular
      scan = self._scan(robot.scan, observation.seed, robot_id, 0)
      sensed[robot_id] = SensedObservation(scan, Odometry(robot.pose, (0.0, 0.0)))
    return sensed

  def step(self, observation: Observation) -> dict[str, SensedObservation]:
    """Updates odometry and returns sensed data for the robots reported in a step."""
    sensed = {}
    options = self._config["odometry"]
    for robot_id, robot in observation.robots.items():
      previous, odom, linear, angular = self._state[robot_id]
      x, y, heading = robot.pose
      delta_x, delta_y = x - previous[0], y - previous[1]
      c, s = math.cos(previous[2]), math.sin(previous[2])
      dx, dy = c * delta_x + s * delta_y, -s * delta_x + c * delta_y
      turn = _yaw(heading - previous[2])
      distance = math.hypot(dx, dy)
      draw = _normal(observation.seed, robot_id, "odometry", observation.step, np.arange(2))
      noisy_dx, noisy_dy = dx * (1 + linear), dy * (1 + linear)
      if distance:
        sigma_t = options["translation_stddev_per_meter"] * distance + options["translation_stddev_per_radian"] * abs(turn)
        error = sigma_t * float(draw[0])
        noisy_dx += (dx / distance) * error
        noisy_dy += (dy / distance) * error
      sigma_r = options["rotation_stddev_per_meter"] * distance + options["rotation_stddev_per_radian"] * abs(turn)
      noisy_turn = turn * (1 + angular) + sigma_r * float(draw[1])
      c, s = math.cos(odom[2]), math.sin(odom[2])
      pose = (odom[0] + c * noisy_dx - s * noisy_dy, odom[1] + s * noisy_dx + c * noisy_dy,
              _yaw(odom[2] + noisy_turn))
      velocity = ((-1 if noisy_dx < 0 else 1) * math.hypot(noisy_dx, noisy_dy) / self._period,
                  noisy_turn / self._period)
      self._state[robot_id] = robot.pose, pose, linear, angular
      scan = self._scan(robot.scan, observation.seed, robot_id, observation.step)
      sensed[robot_id] = SensedObservation(scan, Odometry(pose, velocity))
    return sensed
