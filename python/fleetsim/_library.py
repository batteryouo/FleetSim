"""Loads the FleetSim shared library and declares the parts of the C ABI the package uses."""
import ctypes as C
import os
import sys
from pathlib import Path

API_VERSION = 100
PROTOCOL_VERSION = 5
LIBRARY_NAME = "fleetsim.dll" if sys.platform == "win32" else "libfleetsim.so.0.1"

OK = 0
INVALID_ARGUMENT = 1
TARGET_DOOR = 1
DOOR_OPEN = 2
DOOR_CLOSE = 4
KEEP_ALL = 0
KEEP_INCIDENTS = 1
DOOR_STATES = ("closed", "opening", "open", "closing")
ANNOTATION_ALL = 0
ANNOTATION_POINT = 1
ANNOTATION_DOOR = 2
ANNOTATION_ZONE = 3
ANNOTATION_OTHER = 4

class Error(RuntimeError):
  """A failure reported by the library: `code` is the fsim_status value and `name` its status name."""
  def __init__(self, code: int, name: str, message: str):
    super().__init__(message)
    self.code = code
    self.name = name
    self.message = message

class LaunchOptions(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("godot_path", C.c_char_p), ("sim_path", C.c_char_p),
              ("bind", C.c_char_p), ("startup_timeout_ms", C.c_uint32), ("request_timeout_ms", C.c_uint32),
              ("stop_timeout_ms", C.c_uint32), ("log_path", C.c_char_p)]

class ResetOptions(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("doors_json", C.c_char_p), ("obstacles_json", C.c_char_p)]

class Command(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("target_kind", C.c_int32), ("target_id", C.c_char_p),
              ("command", C.c_int32), ("params_json", C.c_char_p)]

class ScanView(C.Structure):
  _fields_ = [("angle_min", C.c_double), ("angle_max", C.c_double), ("angle_increment", C.c_double),
              ("range_min", C.c_double), ("range_max", C.c_double), ("ranges", C.c_void_p),
              ("count", C.c_size_t)]

class RobotView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("id", C.c_char_p), ("active", C.c_int32),
              ("terminated_this_step", C.c_int32), ("pose", C.c_double * 3), ("velocity", C.c_double * 2),
              ("scan", ScanView), ("has_sensed", C.c_int32), ("sensed_scan", ScanView),
              ("sensed_pose", C.c_double * 3), ("sensed_velocity", C.c_double * 2)]

class EventView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("type", C.c_char_p), ("robot", C.c_char_p), ("with_", C.c_char_p),
              ("other", C.c_char_p), ("time", C.c_double), ("json", C.c_char_p)]

class DoorView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("id", C.c_char_p), ("state", C.c_int32), ("fraction", C.c_double),
              ("blocked", C.c_int32)]

class ObstacleView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("id", C.c_char_p), ("type", C.c_char_p), ("pose", C.c_double * 3)]

class AnnotationView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("id", C.c_char_p), ("kind", C.c_int32), ("label", C.c_char_p),
              ("room", C.c_char_p), ("center", C.c_double * 2), ("size", C.c_double * 2), ("yaw", C.c_double),
              ("width", C.c_double), ("has_nav_point", C.c_int32), ("nav_point", C.c_double * 2),
              ("has_motion", C.c_int32), ("json", C.c_char_p)]

class PrimitiveView(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("id", C.c_char_p), ("center", C.c_double * 2),
              ("size", C.c_double * 2), ("yaw", C.c_double), ("z_min", C.c_double), ("z_max", C.c_double),
              ("kind", C.c_char_p), ("lidar_transparent", C.c_int32), ("json", C.c_char_p)]

class RecorderOptions(C.Structure):
  _fields_ = [("struct_size", C.c_uint32), ("keep", C.c_int32), ("include_scans", C.c_int32)]

STRUCTS = {"fsim_launch_options": LaunchOptions, "fsim_reset_options": ResetOptions, "fsim_command": Command,
           "fsim_scan": ScanView, "fsim_robot_view": RobotView, "fsim_event_view": EventView,
           "fsim_door_view": DoorView, "fsim_obstacle_view": ObstacleView, "fsim_annotation_view": AnnotationView,
           "fsim_primitive_view": PrimitiveView, "fsim_recorder_options": RecorderOptions}

def library_path() -> Path:
  """The library file: `FLEETSIM_LIBRARY` if set, otherwise the file bundled next to this package."""
  configured = os.environ.get("FLEETSIM_LIBRARY")
  return Path(configured) if configured else Path(__file__).with_name(LIBRARY_NAME)

def _declare(lib):
  P, H, S, Z = C.POINTER, C.c_void_p, C.c_int32, C.c_size_t
  doubles = P(C.c_double)
  signatures = {
    "fsim_api_version": (C.c_uint32, []),
    "fsim_protocol_version": (C.c_uint32, []),
    "fsim_status_name": (C.c_char_p, [S]),
    "fsim_last_error": (C.c_char_p, []),
    "fsim_world_launch": (S, [P(LaunchOptions), P(H)]),
    "fsim_world_connect": (S, [C.c_char_p, C.c_uint32, P(H)]),
    "fsim_world_close": (S, [H]),
    "fsim_world_free": (None, [H]),
    "fsim_world_configure": (S, [H, C.c_char_p, Z]),
    "fsim_config_from_files": (S, [C.c_char_p, C.c_char_p, C.c_char_p, P(C.c_char_p), Z, P(H)]),
    "fsim_config_merge": (S, [C.c_char_p, C.c_char_p, P(H)]),
    "fsim_config_load_catalog": (S, [C.c_char_p, P(H)]),
    "fsim_string_free": (None, [H]),
    "fsim_world_reset": (S, [H, C.c_uint64, doubles, Z, P(ResetOptions), P(H)]),
    "fsim_world_step": (S, [H, doubles, Z, P(Command), Z, P(H)]),
    "fsim_observation_seed": (C.c_uint64, [H]),
    "fsim_observation_step": (C.c_uint64, [H]),
    "fsim_observation_time": (C.c_double, [H]),
    "fsim_observation_robot_count": (Z, [H]),
    "fsim_observation_robot": (S, [H, Z, P(RobotView)]),
    "fsim_observation_event_count": (Z, [H]),
    "fsim_observation_event": (S, [H, Z, P(EventView)]),
    "fsim_observation_door_count": (Z, [H]),
    "fsim_observation_door": (S, [H, Z, P(DoorView)]),
    "fsim_observation_obstacle_count": (Z, [H]),
    "fsim_observation_obstacle": (S, [H, Z, P(ObstacleView)]),
    "fsim_observation_pedestrians": (Z, [H, P(H), P(H), P(H)]),
    "fsim_observation_pedestrian_id": (C.c_char_p, [H, Z]),
    "fsim_observation_free": (None, [H]),
    "fsim_map_load": (S, [C.c_char_p, P(H)]),
    "fsim_world_map": (S, [H, P(H)]),
    "fsim_map_free": (None, [H]),
    "fsim_map_id": (C.c_char_p, [H]),
    "fsim_map_version": (C.c_uint32, [H]),
    "fsim_map_annotation_count": (Z, [H, S]),
    "fsim_map_annotation": (S, [H, S, Z, P(AnnotationView)]),
    "fsim_map_find": (S, [H, C.c_char_p, P(AnnotationView)]),
    "fsim_map_primitive_count": (Z, [H]),
    "fsim_map_primitive": (S, [H, Z, P(PrimitiveView)]),
    "fsim_map_find_primitive": (S, [H, C.c_char_p, P(PrimitiveView)]),
    "fsim_recorder_open": (S, [C.c_char_p, P(RecorderOptions), P(H)]),
    "fsim_world_attach_recorder": (S, [H, H]),
    "fsim_recorder_mark": (S, [H, C.c_char_p, C.c_char_p, C.c_char_p]),
    "fsim_recorder_status": (S, [H, P(C.c_char_p)]),
    "fsim_recorder_close": (S, [H]),
    "fsim_recorder_free": (None, [H]),
  }
  for name, (result, arguments) in signatures.items():
    function = getattr(lib, name)
    function.restype = result
    function.argtypes = arguments

def _load():
  path = library_path()
  if not path.is_file():
    raise ImportError(f"FleetSim library not found at {path}; install the wheel or set FLEETSIM_LIBRARY")
  # CDLL, not PyDLL, so every call releases the GIL.
  lib = C.CDLL(str(path.resolve()))
  _declare(lib)
  versions = (lib.fsim_api_version(), lib.fsim_protocol_version())
  if versions != (API_VERSION, PROTOCOL_VERSION):
    raise ImportError(f"{path} has API version {versions[0]} and protocol {versions[1]}; "
                      f"this package needs API version {API_VERSION} and protocol {PROTOCOL_VERSION}")
  return lib, path.resolve()

lib, PATH = _load()

def status_name(status: int) -> str:
  return lib.fsim_status_name(status).decode("utf-8")

def check(status: int) -> None:
  """Raises Error for a failed call. Call it right after the call, on the same thread."""
  if status != OK:
    message = (lib.fsim_last_error() or b"").decode("utf-8", "replace")
    raise Error(status, status_name(status), message)

def take_string(pointer: C.c_void_p) -> str:
  """Copies and frees a string the library returned through `char**`."""
  try:
    return C.string_at(pointer).decode("utf-8")
  finally:
    lib.fsim_string_free(pointer)

def text(value: str | os.PathLike | None) -> bytes | None:
  """UTF-8 bytes for a string or path argument; None stays NULL. Rejects NUL, which C would cut the string at."""
  if value is None:
    return None
  value = os.fspath(value)
  if not isinstance(value, str):
    raise TypeError("Expected a str or path")
  if "\0" in value:
    raise ValueError("Strings passed to the library must not contain NUL characters")
  return value.encode("utf-8")

def add_note(error: BaseException, message: str) -> None:
  """Attaches a secondary failure to an exception that is already propagating (Python 3.11 and newer)."""
  if hasattr(error, "add_note"):
    error.add_note(message)
