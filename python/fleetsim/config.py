"""World configuration as JSON text, built and edited through the library."""
import ctypes as C
import json
import os
from collections.abc import Mapping, Sequence

from fleetsim._library import check, lib, take_string, text

def _json(value: Mapping | str) -> str:
  if isinstance(value, str):
    if "\0" in value:
      raise ValueError("JSON text must not contain NUL characters")
    return value
  if isinstance(value, Mapping):
    return json.dumps(value, allow_nan=False)
  raise TypeError("Expected a dict or JSON text")

class Config:
  """The configure input: `map`, `robot_spec`, `robots` and the options in docs/protocol.md and docs/noise.md.

  A `pedestrians`, `obstacles` or `noise` value of None counts as absent.
  """
  def __init__(self, value: Mapping | str):
    self._text = _json(value)
  @classmethod
  def from_files(cls, map_path: str | os.PathLike, robot_spec_path: str | os.PathLike,
                 noise_path: str | os.PathLike | None, robots: Sequence[str]) -> "Config":
    """Loads a compiled map, one robot spec and optional noise YAML for the given robot IDs."""
    if isinstance(robots, str):
      raise TypeError("robots must be a sequence of robot IDs")
    ids = [text(robot) for robot in robots]
    array = (C.c_char_p * max(len(ids), 1))(*ids)
    output = C.c_void_p()
    check(lib.fsim_config_from_files(text(map_path), text(robot_spec_path), text(noise_path), array, len(ids),
                                     C.byref(output)))
    return cls(take_string(output))
  @staticmethod
  def load_catalog(path: str | os.PathLike) -> dict:
    """The movable entries of an obstacle catalog YAML, keyed by ID, for the `obstacles` option's `catalog`."""
    output = C.c_void_p()
    check(lib.fsim_config_load_catalog(text(path), C.byref(output)))
    return json.loads(take_string(output))
  def merge(self, patch: Mapping | str) -> "Config":
    """Replaces each top-level key with the value from `patch` and returns this configuration."""
    output = C.c_void_p()
    check(lib.fsim_config_merge(self._text.encode("utf-8"), _json(patch).encode("utf-8"), C.byref(output)))
    self._text = take_string(output)
    return self
  @property
  def text(self) -> str:
    return self._text
  def to_dict(self) -> dict:
    return json.loads(self._text)
