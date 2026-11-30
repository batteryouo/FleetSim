"""Measures headless World request time with twenty pedestrians and three stationary robots."""
import argparse
import copy
import json
import math
from pathlib import Path
import platform
import statistics
import time

from assets.build import ROOT
from env import World
from tools.m3_fixtures import robot_spec

def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--steps", type=int, default=3000)
  parser.add_argument("--repeats", type=int, default=5)
  parser.add_argument("--output", type=Path, default=ROOT / "tmp/benchmarks/m6.json")
  args = parser.parse_args()
  output = args.output.resolve()
  if not output.is_relative_to((ROOT / "tmp").resolve()):
    parser.error("Benchmark output must stay under ignored tmp/")
  if args.steps < 100 or args.repeats < 1:
    parser.error("At least 100 steps and a positive repeat count are required")
  ward = copy.deepcopy(json.loads((ROOT / "sim/generated/synthetic_ward.json").read_text(encoding="utf-8")))
  ward["annotations"].append({"id": "benchmark_spawn", "kind": "zone", "label": "Benchmark spawn",
                              "center": [6, 0], "size": [10, 2.8], "yaw": 0})
  poses = {f"r{i}": [2 + 4 * i, 5, 0] for i in range(3)}
  samples, repeat_medians, activity = [], [], []
  for repeat in range(args.repeats):
    with World.launch() as world:
      world.configure(ward, robot_spec(), poses, pedestrians={"count": 20, "spawn_regions": ["benchmark_spawn"],
                                                             "avoid_robots": True, "observe": True})
      world.reset(2026 + repeat, poses)
      actions = {robot: [0, 0] for robot in poses}
      for _ in range(20):
        world.step(actions)
      run, speeds, fractions = [], [], []
      for _ in range(args.steps):
        started = time.perf_counter_ns()
        observation = world.step(actions)
        run.append((time.perf_counter_ns() - started) / 1e6)
        if observation.events or len(world.active_robots) != 3:
          raise RuntimeError("Benchmark must retain three active robots")
        pedestrian_speeds = [math.hypot(*p.velocity) for p in observation.pedestrians.values()]
        speeds.append(statistics.mean(pedestrian_speeds))
        fractions.append(sum(speed > 0.05 for speed in pedestrian_speeds) / len(pedestrian_speeds))
      window_speeds = [sum(speeds[:100])]
      window_fractions = [sum(fractions[:100])]
      for index in range(100, len(run)):
        window_speeds.append(window_speeds[-1] + speeds[index] - speeds[index - 100])
        window_fractions.append(window_fractions[-1] + fractions[index] - fractions[index - 100])
      metrics = {"seed": 2026 + repeat, "mean_pedestrian_speed_m_s": statistics.mean(speeds),
                 "fraction_moving": statistics.mean(fractions),
                 "min_10s_mean_speed_m_s": min(window_speeds) / 100,
                 "min_10s_fraction_moving": min(window_fractions) / 100}
      activity.append(metrics)
      if (metrics["mean_pedestrian_speed_m_s"] <= 0.3 or metrics["fraction_moving"] <= 0.5
          or metrics["min_10s_mean_speed_m_s"] <= 0.05 or metrics["min_10s_fraction_moving"] <= 0.1):
        raise RuntimeError(f"Crowd activity fell below the moving-crowd benchmark requirement: {metrics}")
      samples.append(run)
      repeat_medians.append(statistics.median(run))
  report = {"platform": platform.platform(), "python": platform.python_version(), "robots": 3, "pedestrians": 20,
            "physics_dt": 0.01, "substeps": 10, "beams_per_robot": 400, "observe": True, "avoid_robots": True,
            "scope": "Python typed step round trip, native pedestrian/collision stepping and Jolt+leg lidar",
            "map": "synthetic_ward with an in-memory 10 x 2.8 m corridor spawn zone; tracked geometry unchanged",
            "godot_binary": "GODOT_BIN headless executable; not an exported release throughput qualification",
            "warmup_steps": 20, "steps_per_repeat": args.steps, "repeat_medians_ms": repeat_medians,
            "median_step_ms": statistics.median(repeat_medians), "activity_per_repeat": activity,
            "mean_pedestrian_speed_m_s": statistics.mean(a["mean_pedestrian_speed_m_s"] for a in activity),
            "fraction_moving": statistics.mean(a["fraction_moving"] for a in activity), "samples_ms": samples}
  output.parent.mkdir(parents=True, exist_ok=True)
  output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
  print(json.dumps({key: value for key, value in report.items() if key != "samples_ms"}, indent=2))

if __name__ == "__main__":
  main()
