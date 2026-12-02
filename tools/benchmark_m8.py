"""Compare typed step latency with bare openings, parked leaves and door commands."""
import argparse
import copy
import json
import math
import statistics
import time

from assets.build import ROOT, compile_map
from assets.doors import DoorCompiler
from env import World
from tools.m3_fixtures import robot_spec

def maps():
  bare = compile_map(ROOT / "spec/maps/synthetic_ward.yaml")
  bare["annotations"].append(dict(kind="zone", id="test_spawn", label="Spawn", center=[6, 0], size=[10, 2.8], yaw=0))
  equipped = copy.deepcopy(bare)
  compiler = DoorCompiler(bare["primitives"])
  for a in equipped["annotations"]:
    if a["kind"] != "door":
      continue
    x, y = a["center"]
    angle = a["yaw"]
    start = -.5*a["width"]+.035
    sign = 1 if y > 0 else -1
    leaf = dict(hinge=[x+start*math.cos(angle), y+start*math.sin(angle)], width=a["width"]-.07,
                closed_yaw=angle, open_yaw=angle+sign*math.pi/2, swing=sign)
    a["motion"] = compiler.compile(a, dict(kind="single_swing", default_state="open", leaves=[leaf]))
  return bare, equipped

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--steps", type=int, default=300)
  parser.add_argument("--repeats", type=int, default=3)
  args = parser.parse_args()
  if args.steps < 40 or args.repeats < 1:
    parser.error("Use at least 40 steps and a positive repeat count")
  bare, equipped = maps()
  robot = robot_spec()
  robot["lidar"]["beam_count"] = 360
  poses = {f"r{i}": [x, y, 0] for i, (x, y) in enumerate([(2, 5), (6, 5), (10, 5), (2, -5), (6, -5)])}
  actions = {k:[0, 0] for k in poses}
  options = dict(count=20, spawn_regions=["test_spawn"], avoid_robots=True, observe=True)
  samples = {k:[] for k in ("bare", "parked", "cycling")}
  changes = 0
  with World.launch() as w:
    for repeat in range(args.repeats):
      for mode in (list(samples) if repeat%2 == 0 else reversed(samples)):
        w.configure(bare if mode == "bare" else equipped, robot, poses, pedestrians=options)
        prev = w.reset(2026+repeat, poses)
        for i in range(args.steps+20):
          commands = None
          if mode == "cycling" and i%20 == 0:
            commands = {k:("close" if i%40 == 0 else "open") for k in prev.doors}
          start = time.perf_counter_ns()
          obs = w.step(actions, commands)
          elapsed = (time.perf_counter_ns()-start)/1e6
          if i >= 20:
            samples[mode].append(elapsed)
            changes += sum(v.fraction != prev.doors[k].fraction for k, v in obs.doors.items())
          if obs.events:
            raise RuntimeError("Benchmark robot terminated")
          prev = obs
  if not changes:
    raise RuntimeError("No doors moved")
  report = dict(robots=5, beams=360, pedestrians=20, steps=args.steps, repeats=args.repeats,
                doors=sum("motion" in a for a in equipped["annotations"]), changed_fractions=changes)
  for mode, times in samples.items():
    median = statistics.median(times)
    quantiles = statistics.quantiles(times, n=20)
    overhead = 100*(median/statistics.median(samples["bare"])-1)
    report[mode] = dict(median_ms=median, p05_ms=quantiles[0], p95_ms=quantiles[-1],
                        overhead_percent=overhead, above_20_percent=overhead > 20)
  print(json.dumps(report, indent=2))

if __name__ == "__main__":
  main()
