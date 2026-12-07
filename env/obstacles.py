"""Load movable obstacle types for World configuration."""
from pathlib import Path

import yaml

def load_catalog(path) -> dict:
  """Returns the movable entries of a YAML catalog as a protocol catalog map."""
  source = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
  result = {}
  seen = set()
  for entry in source["entries"]:
    name = entry["id"]
    if name in seen:
      raise ValueError(f"Duplicate catalog id: {name}")
    seen.add(name)
    if entry["kind"] == "movable":
      result[name] = {"parts": entry["parts"], "lidar_transparent": entry["lidar_transparent"]}
  return result
