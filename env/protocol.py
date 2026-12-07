"""World protocol encoding and reply types; see docs/protocol.md."""
from dataclasses import dataclass, field
from typing import Literal
import math

import msgpack
import numpy as np

PROTOCOL_VERSION = 5
DoorLayout = dict[str, Literal["open", "closed"]]
DoorCommands = dict[str, Literal["open", "close"]]
MAX_SEED = 2 ** 63 - 1

class ProtocolError(RuntimeError):
  """An error reply from the World; `code` is the protocol error code."""
  def __init__(self, code: str, message: str):
    super().__init__(f"{code}: {message}")
    self.code = code
    self.message = message

@dataclass(frozen=True)
class Scan:
  """One lidar scan with ROS LaserScan semantics; `ranges` is a read-only float64 array."""
  angle_min: float
  angle_max: float
  angle_increment: float
  range_min: float
  range_max: float
  ranges: np.ndarray

@dataclass(frozen=True)
class Odometry:
  """Sensed REP-103 pose and mean (v, w) over the control period."""
  pose: tuple
  velocity: tuple

@dataclass(frozen=True)
class SensedObservation:
  scan: Scan
  odometry: Odometry

@dataclass(frozen=True)
class RobotObservation:
  """Ground-truth REP-103 pose (x, y, yaw), applied velocity (v, w), and lidar scan.

  `terminated` is true in the reply for the step in which the robot collided; the robot then stays
  in the World as an obstacle and is absent from later observations.
  """
  pose: tuple
  velocity: tuple
  terminated: bool
  scan: Scan
  sensed: SensedObservation | None = None

@dataclass(frozen=True)
class PedestrianObservation:
  """Optional ground-truth body pose, Cartesian velocity, and two leg centres."""
  pose: tuple
  velocity: tuple
  legs: tuple

@dataclass(frozen=True)
class DoorObservation:
  state: Literal["closed", "opening", "open", "closing"]
  fraction: float
  blocked: bool

@dataclass(frozen=True)
class ObstacleObservation:
  """Obstacle type and REP-103 pose (x, y, yaw) at reset."""
  type: str
  pose: tuple

@dataclass(frozen=True)
class Observation:
  """World state after a reset or step; `time` is `step` control periods in seconds.

  `robots` holds the robots that were active when the request began. `events` lists collision
  maps `{type, robot, with, other, time}` in time order; see docs/protocol.md.
  """
  seed: int
  step: int
  time: float
  robots: dict
  events: list
  pedestrians: dict | None = None
  doors: dict[str, DoorObservation] = field(default_factory=dict)
  obstacles: dict[str, ObstacleObservation] | None = None

def encode(message: dict) -> bytes:
  return msgpack.packb(message, use_bin_type=True)
def decode(payload: bytes) -> dict:
  try:
    reply = msgpack.unpackb(payload, raw=False, strict_map_key=True)
  except (ValueError, msgpack.ExtraData, msgpack.FormatError, msgpack.StackError) as error:
    raise ProtocolError("malformed", f"Undecodable reply: {error}") from error
  if not isinstance(reply, dict) or reply.get("protocol") != PROTOCOL_VERSION:
    raise ProtocolError("protocol_version", f"Expected a protocol {PROTOCOL_VERSION} reply")
  if reply.get("type") == "error":
    raise ProtocolError(reply.get("code", "unknown"), reply.get("message", ""))
  return reply
def request(type_: str, **fields) -> dict:
  return {"protocol": PROTOCOL_VERSION, "type": type_, **fields}
def vector(values, width: int, label: str) -> list:
  """Validates a finite numeric sequence and returns it as float64 values."""
  values = [float(value) for value in values]
  if len(values) != width or not all(math.isfinite(value) for value in values):
    raise ValueError(f"{label} must contain {width} finite numbers")
  return values
def _robot_observation(data: dict) -> RobotObservation:
  scan = data["scan"]
  if len(scan["ranges"]) % 8:
    raise ProtocolError("malformed", "ranges must be little-endian float64 values")
  ranges = np.frombuffer(scan["ranges"], dtype="<f8")
  return RobotObservation(tuple(data["pose"]), tuple(data["velocity"]), data["terminated"],
    Scan(scan["angle_min"], scan["angle_max"], scan["angle_increment"], scan["range_min"], scan["range_max"], ranges))
def observation(reply: dict) -> Observation:
  robots = {robot_id: _robot_observation(data) for robot_id, data in reply["robots"].items()}
  pedestrians = None
  if "pedestrians" in reply:
    pedestrians = {key: PedestrianObservation(tuple(data["pose"]), tuple(data["velocity"]),
                    tuple(tuple(leg) for leg in data["legs"])) for key, data in reply["pedestrians"].items()}
  doors = {key: DoorObservation(**data) for key, data in reply.get("doors", {}).items()}
  obstacles = None
  if "obstacles" in reply:
    obstacles = {key: ObstacleObservation(data["type"], tuple(data["pose"])) for key, data in reply["obstacles"].items()}
  return Observation(reply["seed"], reply["step"], reply["time"], robots, reply["events"], pedestrians, doors, obstacles)
