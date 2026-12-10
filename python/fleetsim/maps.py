"""Compiled map queries. Values are copied out of the library, so a Map holds no native handle."""
import ctypes as C
import json
import os
from dataclasses import dataclass

from fleetsim._library import (ANNOTATION_ALL, ANNOTATION_DOOR, ANNOTATION_POINT, ANNOTATION_ZONE, AnnotationView,
                               PrimitiveView, check, lib, text)

@dataclass(frozen=True)
class Annotation:
  """A map annotation in REP-103 metres and radians; `data` is the whole annotation as a dict.

  Fields that do not apply to the kind are None. Points have `label`, `center` and `nav_point`; doors have `room` (None
  for a door that belongs to no room), `center`, `yaw`, `width`, `nav_point` and `has_motion`, which is false for
  doors that are always open; zones have `label`, `center`, `size` and `yaw`. A kind that this version does not
  know has only `id`, `kind` and `data`.
  """
  id: str
  kind: str
  label: str | None
  room: str | None
  center: tuple | None
  size: tuple | None
  yaw: float | None
  width: float | None
  nav_point: tuple | None
  has_motion: bool | None
  data: dict

@dataclass(frozen=True)
class Primitive:
  """A box with footprint `center` and `size`, `yaw`, and heights from `z_min` to `z_max`. `kind` is the obstacle
  kind, or None for walls; `data` is the whole primitive as a dict."""
  id: str
  center: tuple
  size: tuple
  yaw: float
  z_min: float
  z_max: float
  kind: str | None
  lidar_transparent: bool
  data: dict

_KINDS = {ANNOTATION_POINT: ("point", frozenset({"label", "center", "nav_point"})),
          ANNOTATION_DOOR: ("door", frozenset({"room", "center", "yaw", "width", "nav_point", "has_motion"})),
          ANNOTATION_ZONE: ("zone", frozenset({"label", "center", "size", "yaw"}))}

def _text(value: bytes | None) -> str | None:
  return None if value is None else value.decode("utf-8")

def _view(view_type):
  view = view_type()
  view.struct_size = C.sizeof(view_type)
  return view

def _annotation(handle: int, index: int) -> Annotation:
  view = _view(AnnotationView)
  check(lib.fsim_map_annotation(handle, ANNOTATION_ALL, index, C.byref(view)))
  data = json.loads(_text(view.json))
  kind, fields = _KINDS.get(view.kind, (data["kind"], frozenset()))
  values = {"label": _text(view.label), "room": _text(view.room), "center": tuple(view.center),
            "size": tuple(view.size), "yaw": view.yaw, "width": view.width,
            "nav_point": tuple(view.nav_point) if view.has_nav_point else None, "has_motion": bool(view.has_motion)}
  return Annotation(_text(view.id), kind, **{key: value if key in fields else None for key, value in values.items()},
                    data=data)

def _primitive(handle: int, index: int) -> Primitive:
  view = _view(PrimitiveView)
  check(lib.fsim_map_primitive(handle, index, C.byref(view)))
  return Primitive(_text(view.id), tuple(view.center), tuple(view.size), view.yaw, view.z_min, view.z_max,
                   _text(view.kind), bool(view.lidar_transparent), json.loads(_text(view.json)))

class Map:
  """A compiled map from `Map.load(path)` or `World.map()`.

  `annotations` and `primitives` are tuples in compiled order; `points`, `doors` and `zones` are dicts keyed by
  ID in compiled order. The map reports geometry and labels only; their meaning belongs to the caller.
  """
  def __init__(self, handle: int):
    try:
      self.id = _text(lib.fsim_map_id(handle))
      self.version = lib.fsim_map_version(handle)
      count = lib.fsim_map_annotation_count(handle, ANNOTATION_ALL)
      self.annotations = tuple(_annotation(handle, i) for i in range(count))
      self.primitives = tuple(_primitive(handle, i) for i in range(lib.fsim_map_primitive_count(handle)))
    finally:
      lib.fsim_map_free(handle)
    self.points, self.doors, self.zones = ({item.id: item for item in self.annotations if item.kind == kind}
                                           for kind in ("point", "door", "zone"))
    self._annotations = {item.id: item for item in self.annotations}
    self._primitives = {item.id: item for item in self.primitives}
  @classmethod
  def load(cls, path: str | os.PathLike) -> "Map":
    """Loads compiled map JSON, version 1 or 2. Raises Error with name "io" for an unreadable file and
    "invalid_argument" for malformed content."""
    handle = C.c_void_p()
    check(lib.fsim_map_load(text(path), C.byref(handle)))
    return cls(handle.value)
  def find(self, annotation_id: str) -> Annotation:
    """The annotation with this ID; raises KeyError for an unknown ID."""
    return self._annotations[annotation_id]
  def find_primitive(self, primitive_id: str) -> Primitive:
    """The primitive with this ID, such as the `other` of a collision with the map; raises KeyError if unknown."""
    return self._primitives[primitive_id]
