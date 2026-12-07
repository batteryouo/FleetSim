"""Re-run a recorded episode from its seed and actions and report the first divergence."""
import argparse
import sys

from env import World, ProtocolError, protocol
from env.recording import frame_from_reply, load_episode, observed_configure

COMPARED = ("robots", "pedestrians", "doors", "events", "obstacles")

def first_difference(recorded, replayed, path=""):
  """Returns (path, recorded, replayed) for the first unequal leaf, or None when equal."""
  if isinstance(recorded, dict) and isinstance(replayed, dict):
    for key in list(recorded) + [key for key in replayed if key not in recorded]:
      if key not in recorded or key not in replayed:
        return f"{path}.{key}", recorded.get(key), replayed.get(key)
      found = first_difference(recorded[key], replayed[key], f"{path}.{key}")
      if found:
        return found
    return None
  if isinstance(recorded, list) and isinstance(replayed, list):
    if len(recorded) != len(replayed):
      return f"{path}[len]", len(recorded), len(replayed)
    for index, (a, b) in enumerate(zip(recorded, replayed)):
      found = first_difference(a, b, f"{path}[{index}]")
      if found:
        return found
    return None
  return None if recorded == replayed else (path, recorded, replayed)

def resimulate(path, godot: str | None = None) -> dict | None:
  """Returns None when every frame matches, otherwise {step, field, recorded, replayed}."""
  episode = load_episode(path)
  configure = observed_configure({key: value for key, value in episode.config.items() if key != "noise"})
  if episode.header["format_version"] == 1 and configure.get("protocol") == 4:
    configure = {**configure, "protocol": protocol.PROTOCOL_VERSION}
  header = episode.header
  with World.launch(godot) as world:
    world.request(configure)
    reset = protocol.request("reset", seed=header["seed"], poses=header["poses"])
    if "doors" in header:
      reset["doors"] = header["doors"]
    if "obstacles" in header:
      reset["obstacles"] = header["obstacles"]
    scans = any("scan" in robot for robot in episode.frames[0]["robots"].values())
    previous = None
    for frame in episode.frames:
      message = reset
      if previous is not None:
        message = protocol.request("step", step=previous["step"], actions=frame["actions"])
        if "door_commands" in frame:
          message["doors"] = frame["door_commands"]
      try:
        replayed = frame_from_reply(world.request(message), scans)
      except ProtocolError as error:
        return {"step": frame["step"], "field": "reply", "recorded": "success", "replayed": str(error)}
      for key in COMPARED:
        found = first_difference(frame.get(key), replayed.get(key), key)
        if found:
          return {"step": frame["step"], "field": found[0], "recorded": found[1], "replayed": found[2]}
      previous = frame
  return None

def main(argv=None) -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("episode", help="Recorded episodes/NNNNNN.msgpack file")
  parser.add_argument("--godot", help="Godot console executable (default: GODOT_BIN or PATH)")
  args = parser.parse_args(argv)
  divergence = resimulate(args.episode, args.godot)
  if divergence is None:
    print("identical")
    return 0
  print("diverged at step {step}: {field} recorded {recorded!r}, re-simulated {replayed!r}".format(**divergence))
  return 1

if __name__ == "__main__":
  sys.exit(main())
