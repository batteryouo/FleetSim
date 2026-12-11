"""Observations returned by reset and step.

Arrays are read-only numpy views over buffers owned by the native observation handle. Each view keeps that
handle alive, so it stays valid and unchanged for as long as it is referenced.
"""
import ctypes as C
import json
import weakref
from dataclasses import dataclass

import numpy as np

from fleetsim._library import (DOOR_STATES, DoorView, EventView, ObstacleView, RobotView, ScanView, check, lib)

class _Handle:
  """Owns one native observation; frees it when the Observation and all of its arrays are gone."""
  def __init__(self, value: int):
    self.value = value
    self._finalizer = weakref.finalize(self, lib.fsim_observation_free, value)

class _Buffer:
  """Exposes native doubles to numpy and holds the handle that owns them."""
  def __init__(self, owner: _Handle, address: int, shape: tuple):
    self.owner = owner
    self._interface = {"version": 3, "shape": shape, "typestr": "<f8", "data": (address, True)}
  @property
  def __array_interface__(self):
    return self._interface

def _array(owner: _Handle, address: int | None, shape: tuple) -> np.ndarray:
  if not address or 0 in shape:
    # numpy rejects a NULL address even for an empty shape.
    array = np.empty(shape, dtype=np.float64)
  else:
    array = np.asarray(_Buffer(owner, address, shape))
  array.flags.writeable = False
  return array

def _view(view_type):
  view = view_type()
  view.struct_size = C.sizeof(view_type)
  return view

@dataclass(frozen=True)
class Scan:
  """A lidar scan with ROS LaserScan semantics: angles in radians, ranges in metres."""
  angle_min: float
  angle_max: float
  angle_increment: float
  range_min: float
  range_max: float
  ranges: np.ndarray

@dataclass(frozen=True)
class Sensed:
  """Noisy sensor values: a scan, an odometry pose (x, y, yaw) and a mean velocity (v, w)."""
  scan: Scan
  pose: tuple
  velocity: tuple

@dataclass(frozen=True)
class Robot:
  """Ground truth for one configured robot: pose (x, y, yaw) in metres and radians, velocity (v, w).

  After termination `active` is false and the pose is the contact pose.
  """
  id: str
  active: bool
  terminated_this_step: bool
  pose: tuple
  velocity: tuple
  scan: Scan
  sensed: Sensed | None

@dataclass(frozen=True)
class Event:
  """A World event; `data` is the whole event as a dict, including fields added later. A field that the event
  lacks, that is not a string or that contains NUL is None, and a missing time is NaN."""
  type: str | None
  robot: str | None
  with_: str | None
  other: str | None
  time: float
  data: dict

@dataclass(frozen=True)
class Door:
  state: str
  fraction: float
  blocked: bool

@dataclass(frozen=True)
class Obstacle:
  type: str
  pose: tuple

@dataclass(frozen=True)
class Pedestrians:
  """Pedestrian ground truth: poses (n, 3), Cartesian velocities (n, 2) and leg centres (n, 2, 2)."""
  ids: tuple
  poses: np.ndarray
  velocities: np.ndarray
  legs: np.ndarray
  def __len__(self) -> int:
    return len(self.ids)

def _text(value: bytes | None) -> str:
  return (value or b"").decode("utf-8")
def _optional_text(value: bytes | None) -> str | None:
  return None if value is None else value.decode("utf-8")

class Observation:
  """The World state after a reset or step. `time` is in seconds."""
  def __init__(self, handle: int):
    self._owner = _Handle(handle)
    self._handle = handle
    self.seed = lib.fsim_observation_seed(handle)
    self.step = lib.fsim_observation_step(handle)
    self.time = lib.fsim_observation_time(handle)
    self.robots = tuple(self._robot(i) for i in range(lib.fsim_observation_robot_count(handle)))
    self._index = {robot.id: robot for robot in self.robots}
    self.events = tuple(self._event(i) for i in range(lib.fsim_observation_event_count(handle)))
    self.doors = dict(self._door(i) for i in range(lib.fsim_observation_door_count(handle)))
    self.obstacles = dict(self._obstacle(i) for i in range(lib.fsim_observation_obstacle_count(handle)))
    self.pedestrians = self._pedestrians()
  def robot(self, robot_id: str) -> Robot:
    """The robot with this ID; raises KeyError for an unknown ID."""
    return self._index[robot_id]
  def _scan(self, view: ScanView) -> Scan:
    return Scan(view.angle_min, view.angle_max, view.angle_increment, view.range_min, view.range_max,
                _array(self._owner, view.ranges, (view.count,)))
  def _robot(self, index: int) -> Robot:
    view = _view(RobotView)
    check(lib.fsim_observation_robot(self._handle, index, C.byref(view)))
    sensed = None
    if view.has_sensed:
      sensed = Sensed(self._scan(view.sensed_scan), tuple(view.sensed_pose), tuple(view.sensed_velocity))
    return Robot(_text(view.id), bool(view.active), bool(view.terminated_this_step), tuple(view.pose),
                 tuple(view.velocity), self._scan(view.scan), sensed)
  def _event(self, index: int) -> Event:
    view = _view(EventView)
    check(lib.fsim_observation_event(self._handle, index, C.byref(view)))
    return Event(_optional_text(view.type), _optional_text(view.robot), _optional_text(view.with_),
                 _optional_text(view.other), view.time,
                 json.loads(_text(view.json)))
  def _door(self, index: int) -> tuple:
    view = _view(DoorView)
    check(lib.fsim_observation_door(self._handle, index, C.byref(view)))
    return _text(view.id), Door(DOOR_STATES[view.state], view.fraction, bool(view.blocked))
  def _obstacle(self, index: int) -> tuple:
    view = _view(ObstacleView)
    check(lib.fsim_observation_obstacle(self._handle, index, C.byref(view)))
    return _text(view.id), Obstacle(_text(view.type), tuple(view.pose))
  def _pedestrians(self) -> Pedestrians:
    poses, velocities, legs = C.c_void_p(), C.c_void_p(), C.c_void_p()
    count = lib.fsim_observation_pedestrians(self._handle, C.byref(poses), C.byref(velocities), C.byref(legs))
    ids = tuple(_text(lib.fsim_observation_pedestrian_id(self._handle, i)) for i in range(count))
    owner = self._owner
    return Pedestrians(ids, _array(owner, poses.value, (count, 3)), _array(owner, velocities.value, (count, 2)),
                       _array(owner, legs.value, (count, 2, 2)))
