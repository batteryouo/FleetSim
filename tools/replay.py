"""Open a recorded episode in the 3D replay viewer (sim/viewer/replay.gd)."""
import argparse
from pathlib import Path
import subprocess
import sys

from env.recording import INCIDENT_KINDS, list_episodes
from env.world import SIM_DIR, find_godot

def choose(target: Path, incidents: bool) -> Path:
  """Returns `target` when it is an episode file, otherwise the last (or first incident) episode
  of the recording directory `target`."""
  if target.is_file():
    return target
  episodes = list_episodes(target, INCIDENT_KINDS if incidents else None)
  if not episodes:
    raise SystemExit(f"No {'incident ' if incidents else ''}episodes under {target}")
  return Path(episodes[0 if incidents else -1]["path"])

def main(argv=None) -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("target", type=Path, help="Episode .msgpack file or recording directory")
  parser.add_argument("--incidents", action="store_true", help="Open the first episode with an incident")
  parser.add_argument("--time", type=float, default=0.0, help="Start time in seconds")
  parser.add_argument("--speed", type=float, default=1.0, help="Playback speed")
  parser.add_argument("--paused", action="store_true", help="Start paused")
  parser.add_argument("--godot", help="Godot executable (default: GODOT_BIN or PATH)")
  args = parser.parse_args(argv)
  episode = choose(args.target, args.incidents).resolve()
  command = [args.godot or find_godot(), "--path", str(SIM_DIR), "--script", "res://viewer/replay.gd", "--",
    "--episode", str(episode), "--time", str(args.time), "--speed", str(args.speed)]
  if args.paused:
    command.append("--paused")
  return subprocess.run(command).returncode

if __name__ == "__main__":
  sys.exit(main())
