"""Runs a client-core parity scenario through the Python binding and writes the ABI driver's output format.

Usage: python tests/binding_run.py SCENARIO.json OUTPUT.msgpack. Inputs that the Python API rejects before
calling the library are reported as invalid_argument with a message starting with "python: ".
"""
import json
import sys
from pathlib import Path

import msgpack

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import fleetsim  # noqa: E402

PATCH_KEYS = ("physics_dt", "physics_steps_per_control", "pedestrians", "obstacles", "noise")

class Rejected(Exception):
  def __init__(self, status: str, message: str):
    super().__init__(message)
    self.status = status

def result(call) -> dict:
  try:
    call()
  except fleetsim.Error as error:
    return {"status": error.name, "message": error.message}
  except Rejected as error:
    return {"status": error.status, "message": str(error)}
  except (ValueError, TypeError) as error:
    return {"status": "invalid_argument", "message": f"python: {error}"}
  return {"status": "ok", "message": ""}

def rows(values: list, width: int) -> list:
  if len(values) % width:
    raise ValueError(f"Expected {width} values per configured robot")
  values = [float("nan") if value is None else value for value in values]
  return [values[i:i + width] for i in range(0, len(values), width)]

def door_commands(doors) -> dict | None:
  if doors is None:
    return None
  pairs = doors if isinstance(doors, list) else list(doors.items())
  commands = {}
  for door, command in pairs:
    if door in commands:
      raise ValueError(f"More than one command for door {door}")
    commands[door] = command
  return commands

def scan_data(scan: fleetsim.Scan) -> dict:
  return {"angle_min": scan.angle_min, "angle_max": scan.angle_max, "angle_increment": scan.angle_increment,
          "range_min": scan.range_min, "range_max": scan.range_max,
          "ranges": scan.ranges.astype("<f8", copy=False).tobytes()}

def observation_data(observation: fleetsim.Observation, observes_pedestrians: bool) -> dict:
  robots = {}
  for robot in observation.robots:
    row = robots[robot.id] = {"pose": list(robot.pose), "velocity": list(robot.velocity),
                              "terminated_this_step": robot.terminated_this_step, "active": robot.active,
                              "scan": scan_data(robot.scan)}
    if robot.sensed is not None:
      row["sensed"] = {"scan": scan_data(robot.sensed.scan), "pose": list(robot.sensed.pose),
                       "velocity": list(robot.sensed.velocity)}
  output = {"seed": observation.seed, "step": observation.step, "time": observation.time, "robots": robots,
            "events": [event.data for event in observation.events],
            "doors": {key: {"state": door.state, "fraction": door.fraction, "blocked": door.blocked}
                      for key, door in observation.doors.items()}}
  pedestrians = observation.pedestrians
  if len(pedestrians) or observes_pedestrians:
    output["pedestrians"] = {key: {"pose": pedestrians.poses[i].tolist(),
                                   "velocity": pedestrians.velocities[i].tolist(),
                                   "legs": pedestrians.legs[i].tolist()} for i, key in enumerate(pedestrians.ids)}
  if observation.obstacles:
    output["obstacles"] = {key: {"type": obstacle.type, "pose": list(obstacle.pose)}
                           for key, obstacle in observation.obstacles.items()}
  return output

def run(scenario: dict, directory: Path) -> dict:
  def path(source: dict, key: str) -> Path:
    return directory / source[key]
  world = None
  def launch():
    nonlocal world
    request_timeout = scenario.get("request_timeout_ms", 60000) / 1000
    if "endpoint" in scenario:
      world = fleetsim.World.connect(scenario["endpoint"], request_timeout)
    else:
      world = fleetsim.World.launch(godot=path(scenario, "godot") if "godot" in scenario else None,
                                    sim=path(scenario, "sim") if "sim" in scenario else None,
                                    startup_timeout=scenario.get("startup_timeout_ms", 60000) / 1000,
                                    request_timeout=request_timeout)
  output = {"launch": result(launch), "operations": []}
  if world is None:
    return output
  recorder = None
  def attach(options: dict):
    nonlocal recorder
    recorder = fleetsim.Recorder(path(options, "directory"), keep=options.get("keep", "all"),
                                 include_scans=options.get("include_scans", False))
    world.attach_recorder(recorder)
  if "recorder" in scenario:
    output["recorder"] = result(lambda: attach(scenario["recorder"]))
    if output["recorder"]["status"] != "ok":
      output["close"] = result(world.close)
      return output
  observes_pedestrians = False
  def configure(options: dict):
    nonlocal observes_pedestrians
    noise_file = isinstance(options.get("noise"), str)
    config = fleetsim.Config.from_files(path(options, "map"), path(options, "robot_spec"),
                                        path(options, "noise") if noise_file else None, options["robots"])
    patch = {key: options[key] for key in PATCH_KEYS if key in options and (key != "noise" or not noise_file)}
    if patch:
      config.merge(patch)
    world.configure(config)
    pedestrians = options.get("pedestrians")
    observes_pedestrians = isinstance(pedestrians, dict) and bool(pedestrians.get("observe", False))
  output["configure"] = result(lambda: configure(scenario["config"]))
  if output["configure"]["status"] == "ok":
    for operation in scenario["operations"]:
      kind = operation["type"]
      observation = None
      def apply():
        nonlocal observation
        if kind == "reset":
          observation = world.reset(operation["seed"], rows(operation["poses"], 3), operation.get("doors"),
                                    operation.get("obstacles"))
        elif kind == "step":
          observation = world.step(rows(operation["actions"], 2), door_commands(operation.get("doors")))
        elif kind == "configure":
          configure(operation["config"])
        elif kind == "attach_recorder":
          attach(operation["recorder"])
        elif kind in ("mark", "close_recorder", "recorder_status"):
          if recorder is None:
            raise Rejected("invalid_state", "No recorder")
          if kind == "mark":
            recorder.mark(operation["label"], operation.get("robot"), **operation.get("data", {}))
          elif kind == "close_recorder":
            recorder.close()
          elif recorder.error is not None:
            raise recorder.error
        else:
          raise KeyError(f"Unrecognized scenario operation {kind}")
      entry = result(apply)
      if observation is not None:
        entry["observation"] = observation_data(observation, observes_pedestrians)
      output["operations"].append(entry)
  output["close"] = result(world.close)
  return output

def main(argv: list) -> int:
  if len(argv) != 3:
    print("Usage: binding_run.py SCENARIO.json OUTPUT.msgpack", file=sys.stderr)
    return 2
  source = Path(argv[1])
  scenario = json.loads(source.read_text(encoding="utf-8"))
  Path(argv[2]).write_bytes(msgpack.packb(run(scenario, source.parent)))
  return 0

if __name__ == "__main__":
  sys.exit(main(sys.argv))
