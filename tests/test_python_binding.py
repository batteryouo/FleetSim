"""Tests the Python binding in python/fleetsim against the library built in build/client."""
import dataclasses
import gc
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import weakref
from concurrent.futures import ThreadPoolExecutor
from unittest import mock

import msgpack
import numpy as np
import psutil
import zmq

from assets.doors import DoorCompiler
from env import protocol
from env.obstacles import load_catalog as env_catalog
from env.recording import load_episode
from env.world import find_godot, load_json

ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT / "sim" / "generated"
SPEC = GENERATED / "robots" / "a100.json"
A100_NOISE = ROOT / "spec" / "noise" / "a100.yaml"
CATALOG = ROOT / "spec" / "obstacles" / "catalog.yaml"
LIBRARY = Path(os.environ.get("FLEETSIM_LIBRARY", ROOT / "build" / "client" /
                              ("fleetsim.dll" if os.name == "nt" else "libfleetsim.so.0.1")))
if not LIBRARY.is_file():
  raise unittest.SkipTest("Build the fleetsim library in build/client or set FLEETSIM_LIBRARY")
os.environ["FLEETSIM_LIBRARY"] = str(LIBRARY)
sys.path.insert(0, str(ROOT / "python"))
import fleetsim  # noqa: E402
from fleetsim import _library  # noqa: E402
from fleetsim.observation import _Handle  # noqa: E402

DOOR = "north1_door"
PEDESTRIANS = dict(count=2, spawn_regions=["spawn"], goals=["north0", "utility"], observe=True)
OBSTACLES = dict(catalog={"crate": dict(lidar_transparent=False, parts=[
  dict(center=[0, 0], size=[0.3, 0.3], yaw=0, z_min=0, z_max=0.5, estimated=True)])},
  placements=[dict(type="crate", count=1, regions=["spawn"])], observe=True)

def godot_processes() -> list:
  return [child for child in psutil.Process().children(recursive=True) if "godot" in child.name().lower()]

def native_owner(array: np.ndarray):
  base = array
  while isinstance(base, np.ndarray):
    base = base.base
  return getattr(base, "owner", None)

class LibraryTests(unittest.TestCase):
  def test_struct_sizes_match_the_c_header(self):
    program = LIBRARY.with_name("fleetsim_struct_sizes" + (".exe" if os.name == "nt" else ""))
    if not program.is_file():
      self.skipTest("Build fleetsim_struct_sizes next to the library")
    sizes = json.loads(subprocess.run([str(program)], capture_output=True, text=True, check=True).stdout)
    import ctypes
    self.assertEqual({name: ctypes.sizeof(struct) for name, struct in _library.STRUCTS.items()}, sizes)
  def test_loaded_library_and_versions(self):
    self.assertEqual(_library.PATH, LIBRARY.resolve())
    self.assertEqual(fleetsim.__version__, "0.1.0")
  def test_missing_library_fails_at_import(self):
    environment = dict(os.environ, FLEETSIM_LIBRARY=str(ROOT / "missing" / LIBRARY.name),
                       PYTHONPATH=str(ROOT / "python"))
    process = subprocess.run([sys.executable, "-c", "import fleetsim"], capture_output=True, text=True,
                             env=environment)
    self.assertNotEqual(process.returncode, 0)
    self.assertIn("FleetSim library not found", process.stderr)
  def test_config_helpers(self):
    config = fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["a", "b"])
    data = config.to_dict()
    self.assertEqual(data["robots"], ["a", "b"])
    self.assertNotIn("noise", data)
    self.assertIs(config.merge({"physics_dt": 0.02}), config)
    config.merge('{"physics_steps_per_control": 5}')
    self.assertEqual((config.to_dict()["physics_dt"], config.to_dict()["physics_steps_per_control"]), (0.02, 5))
    noisy = fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, A100_NOISE, ["r"])
    self.assertEqual(noisy.to_dict()["noise"]["version"], 1)
    with self.assertRaises(fleetsim.Error) as caught:
      config.merge("[]")
    self.assertEqual((caught.exception.code, caught.exception.name), (1, "invalid_argument"))
    self.assertTrue(caught.exception.message)
    with self.assertRaises(fleetsim.Error):
      fleetsim.Config.from_files(ROOT / "missing.json", SPEC, None, ["r"])
    with self.assertRaises(ValueError):
      fleetsim.Config.from_files(str(GENERATED / "test_room.json") + "\0.txt", SPEC, None, ["r"])
    with self.assertRaises(ValueError):
      fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["r\0"])
    with self.assertRaises(ValueError):
      config.merge('{"physics_dt": 0.01}\0')
    with self.assertRaises(TypeError):
      fleetsim.Config(5)
    with self.assertRaises(TypeError):
      fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, "r")
  def test_catalog_matches_the_env_loader(self):
    catalog = fleetsim.Config.load_catalog(CATALOG)
    self.assertEqual(json.dumps(catalog), json.dumps(env_catalog(CATALOG)))
    self.assertNotIn("handrail", catalog)
    with self.assertRaises(fleetsim.Error) as caught:
      fleetsim.Config.load_catalog(ROOT / "missing.yaml")
    self.assertEqual(caught.exception.name, "io")
    with tempfile.TemporaryDirectory() as folder:
      duplicate = Path(folder) / "catalog.yaml"
      duplicate.write_text("version: 1\nentries:\n- {id: a, kind: static}\n- {id: a, kind: static}\n",
                           encoding="utf-8")
      with self.assertRaises(fleetsim.Error) as caught:
        fleetsim.Config.load_catalog(duplicate)
      self.assertEqual(caught.exception.name, "invalid_argument")
      self.assertIn("Duplicate catalog id: a", caught.exception.message)
      infinite = Path(folder) / "infinite.yaml"
      infinite.write_text("version: 1\nentries:\n- {id: a, kind: movable, lidar_transparent: false, "
                          "parts: [{yaw: .inf}]}\n", encoding="utf-8")
      with self.assertRaises(fleetsim.Error) as caught:
        fleetsim.Config.load_catalog(infinite)
      self.assertEqual(caught.exception.name, "invalid_argument")
      self.assertIn("entries[0].parts[0].yaw", caught.exception.message)
  def test_maps_copy_their_values_and_raise_key_errors(self):
    path = GENERATED / "synthetic_ward.json"
    ward = load_json(path)
    with mock.patch.object(_library.lib, "fsim_map_free", wraps=_library.lib.fsim_map_free) as free:
      loaded = fleetsim.Map.load(path)
    free.assert_called_once()
    groups = {"point": loaded.points, "door": loaded.doors, "zone": loaded.zones}
    self.assertEqual({kind: len(group) for kind, group in groups.items()},
                     {kind: sum(item["kind"] == kind for item in ward["annotations"]) for kind in groups})
    self.assertEqual(len(loaded.primitives), len(ward["primitives"]))
    point, door, zone = loaded.points["nurse_station"], loaded.doors[DOOR], loaded.zones["spawn"]
    self.assertEqual((point.room, point.size, point.yaw, point.width, point.has_motion), (None,) * 5)
    self.assertEqual((door.label, door.size, door.has_motion), (None, None, False))
    self.assertEqual((zone.room, zone.width, zone.nav_point, zone.has_motion), (None,) * 4)
    self.assertEqual((point.center, point.nav_point), ((1.0, 0.0), (1.0, 0.0)))
    wall, rail = loaded.primitives[0], loaded.find_primitive("rail_part0")
    self.assertEqual((wall.kind, wall.lidar_transparent, rail.kind), (None, False, "static"))
    for find, key in ((loaded.find, "missing"), (loaded.find, "rail_part0"), (loaded.find_primitive, "spawn")):
      with self.assertRaises(KeyError):
        find(key)
    with self.assertRaises(dataclasses.FrozenInstanceError):
      point.label = "changed"
    with self.assertRaises(dataclasses.FrozenInstanceError):
      rail.kind = "movable"
    with self.assertRaises(fleetsim.Error) as caught:
      fleetsim.Map.load(ROOT / "missing.json")
    self.assertEqual(caught.exception.name, "io")
    with self.assertRaises(ValueError):
      fleetsim.Map.load(str(path) + "\0.json")
  def serve_fake_world(self, reset_events: list, step_events: list, recorder=None) -> tuple:
    """Runs configure, reset, step and close against a scripted World and returns both observations."""
    scan = dict(angle_min=-1.0, angle_max=1.0, angle_increment=1.0, range_min=0.1, range_max=5.0,
                ranges=struct.pack("<3d", 1.0, 2.0, 3.0))
    def observation(type_, step, events):
      robot = dict(pose=[0.0, 0.0, 0.0], velocity=[0.0, 0.0], terminated=False, scan=scan)
      reply = dict(protocol=5, type=type_, seed=4, step=step, time=step * 0.1, robots={"r": robot}, events=events)
      # MessagePack str with bytes that are not UTF-8, which Python cannot pack directly.
      return msgpack.packb(reply).replace(msgpack.packb("NOT_UTF8"), b"\xa1\xff")
    replies = {"configure": msgpack.packb(dict(protocol=5, type="configure", robots=["r"])),
               "reset": observation("reset", 0, reset_events), "step": observation("step", 1, step_events),
               "close": msgpack.packb(dict(protocol=5, type="close"))}
    def serve(socket):
      for _ in replies:
        socket.send(replies[msgpack.unpackb(socket.recv(), raw=False)["type"]])
    with zmq.Context() as context, context.socket(zmq.REP) as socket, ThreadPoolExecutor() as pool:
      socket.setsockopt(zmq.RCVTIMEO, 5000)
      served = pool.submit(serve, socket)
      world = fleetsim.World.connect(f"tcp://127.0.0.1:{socket.bind_to_random_port('tcp://127.0.0.1')}", 5.0)
      if recorder is not None:
        world.attach_recorder(recorder)
      world.configure(fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["r"]))
      first = world.reset(4, [(0, 0, 0)])
      second = world.step([(0, 0)])
      world.close()
      served.result()
    return first, second
  def test_events_of_unknown_shape_reach_the_caller(self):
    replaced, nul = chr(0xfffd), "w" + chr(0) + "x"
    first, second = self.serve_fake_world(
      [dict(type="alarm", zone="ward", time=0.0), dict(type="collision", robot=7, other="w", time="late",
                                                        note="NOT_UTF8")],
      [dict(robot="r"), dict(type="NOT_UTF8", robot="r", other=nul, time=True), {"with": None, "time": 3}])
    alarm, collision = first.events
    self.assertEqual((alarm.type, alarm.robot, alarm.with_, alarm.other, alarm.time), ("alarm", None, None, None, 0.0))
    self.assertEqual(alarm.data, dict(type="alarm", zone="ward", time=0.0))
    self.assertEqual((collision.type, collision.robot, collision.with_, collision.other),
                     ("collision", None, None, "w"))
    self.assertTrue(math.isnan(collision.time))
    self.assertEqual((collision.data["robot"], collision.data["note"]), (7, replaced))
    partial, invalid, scalar = second.events
    self.assertEqual((partial.type, partial.robot, partial.data, second.step), (None, "r", dict(robot="r"), 1))
    self.assertTrue(math.isnan(partial.time))
    # A field that is present equals the same field of `data`; a string with NUL is absent.
    self.assertEqual((invalid.type, invalid.robot, invalid.other), (replaced, "r", None))
    self.assertEqual((invalid.data["type"], invalid.data["other"]), (replaced, nul))
    self.assertTrue(math.isnan(invalid.time))
    self.assertEqual((scalar.type, scalar.with_, scalar.time, scalar.data),
                     (None, None, 3.0, {"with": None, "time": 3}))
  def test_recording_indexes_only_complete_collisions(self):
    complete = dict(type="collision", robot="r", time=0.15, other="w")
    complete["with"] = "map"
    reset_events = [dict(type="alarm", zone="ward", time=0.0)]
    step_events = [dict(type="collision", robot="r", other="w", time=0.1), complete, dict(robot="r", time=0.1)]
    with tempfile.TemporaryDirectory() as folder:
      recorder = fleetsim.Recorder(folder)
      first, second = self.serve_fake_world(reset_events, step_events, recorder)
      self.assertIsNone(recorder.error)
      self.assertEqual(second.step, 1)
      episode = Path(folder) / "episodes" / "000001.msgpack"
      index = json.loads(episode.with_suffix(".json").read_text(encoding="utf-8"))
      self.assertEqual([(event["kind"], event["robot"], event["detail"]) for event in index["events"]],
                       [("collision", "r", {"with": "map", "other": "w"})])
      episode.with_suffix(".json").unlink()
      loaded = load_episode(episode)
    self.assertEqual([frame["events"] for frame in loaded.frames], [reset_events, step_events])
    self.assertEqual(loaded.index, index)

class WorldTests(unittest.TestCase):
  def setUp(self):
    try:
      self.godot = find_godot()
    except RuntimeError as error:
      self.skipTest(str(error))
    folder = tempfile.TemporaryDirectory(prefix="fleetsim-binding-")
    self.addCleanup(folder.cleanup)
    self.folder = Path(folder.name)
  def launch(self) -> fleetsim.World:
    world = fleetsim.World.launch(godot=self.godot)
    self.addCleanup(world.close)
    return world
  def test_loaded_catalog_places_obstacles(self):
    world = self.launch()
    config = fleetsim.Config.from_files(GENERATED / "synthetic_ward.json", SPEC, None, ["r"])
    world.configure(config.merge({"obstacles": dict(catalog=fleetsim.Config.load_catalog(CATALOG), observe=True,
                                                    placements=[dict(type="iv_pole", count=1, regions=["spawn"])])}))
    observation = world.reset(3, [(1, 0, 0)])
    self.assertEqual([obstacle.type for obstacle in observation.obstacles.values()], ["iv_pole"])
  def ward_with_motion(self) -> Path:
    ward = load_json(GENERATED / "synthetic_ward.json")
    door = next(a for a in ward["annotations"] if a["id"] == DOOR)
    door["motion"] = DoorCompiler().compile(door, dict(kind="single_swing",
      leaves=[dict(hinge=[5.42, 2.0], width=1.16, closed_yaw=0.0, swing=1)]))
    path = self.folder / "ward.json"
    path.write_text(json.dumps(ward), encoding="utf-8")
    return path
  def test_arrays_are_read_only_and_outlive_their_observation(self):
    world = self.launch()
    config = fleetsim.Config.from_files(GENERATED / "synthetic_ward.json", SPEC, None, ["r"])
    world.configure(config.merge({"pedestrians": PEDESTRIANS, "obstacles": OBSTACLES}))
    first = world.reset(11, [(1, 0, 0)], obstacles={"crate_0": np.array([9, -0.3, 0])})
    robot = first.robot("r")
    self.assertIsNone(robot.sensed)
    self.assertEqual(robot.scan.ranges.shape, (400,))
    self.assertEqual(list(first.obstacles), ["crate_0"])
    self.assertEqual(first.obstacles["crate_0"].type, "crate")
    pedestrians = first.pedestrians
    self.assertEqual((len(pedestrians), pedestrians.ids), (2, ("pedestrian_0", "pedestrian_1")))
    self.assertEqual((pedestrians.poses.shape, pedestrians.velocities.shape, pedestrians.legs.shape),
                     ((2, 3), (2, 2), (2, 2, 2)))
    for array in (robot.scan.ranges, pedestrians.poses, pedestrians.velocities, pedestrians.legs):
      self.assertFalse(array.flags.writeable)
      with self.assertRaises(ValueError):
        array[0] = 1
    ranges, legs = robot.scan.ranges[100:110], pedestrians.legs[1]
    saved_ranges, saved_legs = ranges.copy(), legs.copy()
    owner = native_owner(ranges)
    self.assertIsInstance(owner, _Handle)
    released = owner._finalizer
    observation = weakref.ref(first)
    del first, robot, pedestrians, owner, array
    gc.collect()
    self.assertIsNone(observation())
    self.assertTrue(released.alive)
    previous = None
    for i in range(15):
      current = world.step([(0.4, 0.3 if i < 8 else -0.3)])
      if previous is not None:
        self.assertFalse(np.shares_memory(previous.robots[0].scan.ranges, current.robots[0].scan.ranges))
      previous = current
    self.assertEqual(current.obstacles, {})
    self.assertFalse(np.array_equal(current.robots[0].scan.ranges[100:110], saved_ranges))
    np.testing.assert_array_equal(ranges, saved_ranges)
    np.testing.assert_array_equal(legs, saved_legs)
    self.assertIsInstance(native_owner(ranges), _Handle)
    del ranges, legs
    gc.collect()
    self.assertFalse(released.alive)
    world.configure(config.merge({"pedestrians": None, "obstacles": None}))
    empty = world.reset(1, [(1, 0, 0)]).pedestrians
    self.assertEqual((len(empty), empty.poses.shape, empty.velocities.shape, empty.legs.shape),
                     (0, (0, 3), (0, 2), (0, 2, 2)))
    self.assertFalse(empty.poses.flags.writeable)
  def test_inputs_doors_events_and_errors(self):
    world = self.launch()
    world.configure(fleetsim.Config.from_files(self.ward_with_motion(), SPEC, None, ["z", "a"]))
    self.assertEqual(world.robots, ("z", "a"))
    with self.assertRaises(fleetsim.Error) as caught:
      world.step([(0, 0), (0, 0)])
    self.assertEqual((caught.exception.code, caught.exception.name), (2, "invalid_state"))
    self.assertTrue(caught.exception.message)
    poses = [(6, 0.8, math.pi / 2), (3, 0, 0)]
    for value in (poses, np.array(poses), {"a": poses[1], "z": poses[0]}):
      observation = world.reset(9, value, doors={DOOR: "closed"})
      self.assertEqual([robot.pose for robot in observation.robots], [(6.0, 0.8, math.pi / 2), (3.0, 0.0, 0.0)])
    for value in ({"z": poses[0]}, {"z": poses[0], "a": poses[1], "b": poses[1]}, [(6, 0.8), (3, 0)]):
      with self.assertRaises(ValueError):
        world.reset(9, value)
    for value in ([(0, 0), (0, 0)], np.zeros((2, 2)), {"z": (0, 0), "a": (0, 0)}):
      observation = world.step(value)
    self.assertEqual(observation.step, 3)
    for value in ([], poses[:1], poses + poses[:1]):
      with self.assertRaises(ValueError):
        world.reset(9, value)
    for value in ([], [(0, 0)], [(0, 0)] * 3):
      with self.assertRaises(ValueError):
        world.step(value)
    with self.assertRaises(ValueError):
      world.reset(9, poses, doors={DOOR: "opened"})
    with self.assertRaises(ValueError):
      world.step([(0, 0), (0, 0)], doors={DOOR + "\0suffix": "open"})
    observation = world.step([(0, 0), (0, 0)])
    self.assertEqual((observation.step, observation.doors[DOOR].state), (4, "closed"), "Rejected calls changed nothing")
    with self.assertRaises(ValueError):
      world.step({"z": (0, 0)})
    with self.assertRaises(ValueError):
      world.step([(0, 0), (0, 0)], doors={DOOR: "opened"})
    with self.assertRaises(fleetsim.Error) as caught:
      world.step([(0, 0), (0, 0)], doors={"missing": "close"})
    self.assertEqual(caught.exception.name, "invalid_argument")
    states = [world.step([(0, 0), (0, 0)], doors={DOOR: "open"}).doors[DOOR].state]
    states += [world.step([(0, 0), (0, 0)]).doors[DOOR].state for _ in range(12)]
    states += [world.step([(0, 0), (0, 0)], doors={DOOR: "close"}).doors[DOOR].state]
    states += [world.step([(0, 0), (0, 0)]).doors[DOOR].state for _ in range(12)]
    self.assertEqual(states[0], "opening")
    self.assertIn("open", states)
    self.assertEqual(states[-1], "closed")
    self.assertEqual(world.step([(0, 0), (0, 0)]).step, observation.step + 27, "Rejected steps do not advance")
    collision = None
    for _ in range(40):
      observation = world.step({"z": (1, 0), "a": (0, 0)})
      if observation.robot("z").terminated_this_step:
        collision = observation
        break
    self.assertIsNotNone(collision)
    event, = collision.events
    self.assertEqual((event.type, event.robot, event.with_, event.other), ("collision", "z", "door", DOOR))
    self.assertEqual(event.data["with"], "door")
    self.assertEqual(event.time, event.data["time"])
    self.assertFalse(collision.robot("z").active)
    later = world.step({"a": (0.1, 0)})
    self.assertFalse(later.robot("z").active)
    self.assertFalse(later.robot("z").terminated_this_step)
    with self.assertRaises(ValueError):
      world.step({"z": (0, 0)})
    with self.assertRaises(KeyError):
      later.robot("missing")
  def test_world_map_follows_successful_configures(self):
    world = self.launch()
    with self.assertRaises(fleetsim.Error) as caught:
      world.map()
    self.assertEqual(caught.exception.name, "invalid_state")
    ward, motion = GENERATED / "synthetic_ward.json", self.ward_with_motion()
    world.configure(fleetsim.Config.from_files(motion, SPEC, None, ["r"]))
    first, loaded = world.map(), fleetsim.Map.load(motion)
    self.assertEqual((first.id, first.annotations, first.primitives),
                     (loaded.id, loaded.annotations, loaded.primitives))
    self.assertEqual([door.id for door in first.doors.values() if door.has_motion], [DOOR])
    world.configure(fleetsim.Config.from_files(ward, SPEC, None, ["r"]))
    self.assertFalse(world.map().doors[DOOR].has_motion)
    self.assertTrue(first.doors[DOOR].has_motion)
    other_frame = load_json(ward)
    other_frame["frame"] = "godot"
    path = self.folder / "godot_frame.json"
    path.write_text(json.dumps(other_frame), encoding="utf-8")
    with self.assertRaises(fleetsim.Error) as caught:
      world.configure(fleetsim.Config.from_files(path, SPEC, None, ["r"]))
    self.assertEqual(caught.exception.name, "invalid_argument")
    self.assertEqual(world.map().annotations, fleetsim.Map.load(ward).annotations)
    world.close()
    with self.assertRaises(fleetsim.Error) as caught:
      world.map()
    self.assertEqual(caught.exception.name, "io")
    self.assertTrue(first.doors[DOOR].has_motion)
  def test_world_log_is_kept_at_the_requested_path(self):
    log = self.folder / "world.log"
    with fleetsim.World.launch(godot=self.godot, log=log):
      pass
    self.assertIn("Godot", log.read_text(encoding="utf-8", errors="replace"))
    with self.assertRaises(fleetsim.Error) as caught:
      fleetsim.World.launch(godot=self.godot, log=self.folder / "missing" / "world.log")
    self.assertEqual(caught.exception.name, "io")
  def test_recording_continues_after_the_recorder_object_is_collected(self):
    world = self.launch()
    recorder = fleetsim.Recorder(self.folder / "episodes")
    world.attach_recorder(recorder)
    world.configure(fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["r"]))
    world.reset(4, [(0, 0, 0)])
    with self.assertRaises(ValueError):
      recorder.mark("start\0hidden")
    recorder.mark("start", "r", note="kept")
    self.assertIsNone(recorder.error)
    collected = weakref.ref(recorder)
    del recorder
    gc.collect()
    self.assertIsNone(collected())
    for _ in range(5):
      world.step([(0.2, 0)])
    world.close()
    episode = load_episode(self.folder / "episodes" / "episodes" / "000001.msgpack")
    self.assertEqual([frame["step"] for frame in episode.frames], [0, 1, 2, 3, 4, 5])
    self.assertEqual(episode.index["events"][0]["detail"]["label"], "start")
  def blocked_recorder(self, name: str) -> fleetsim.Recorder:
    spec = load_json(SPEC)
    original = protocol.request("configure", map=load_json(GENERATED / "test_room.json"),
      robot_specs={spec["id"]: spec}, robots=[{"id": "r", "spec": spec["id"]}],
      physics_dt=0.01, physics_steps_per_control=10, noise=None)
    digest = hashlib.sha256(protocol.encode(original)).hexdigest()[:16]
    (self.folder / name / "configs" / f"{digest}.msgpack").mkdir(parents=True)
    return fleetsim.Recorder(self.folder / name)
  def test_recorder_failure_is_reported_and_does_not_fail_the_world(self):
    config = fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["r"])
    world = self.launch()
    recorder = self.blocked_recorder("blocked")
    world.attach_recorder(recorder)
    world.configure(config)
    self.assertEqual(world.reset(1, [(0, 0, 0)]).step, 0)
    self.assertEqual(world.step([(0.1, 0)]).step, 1)
    failure = recorder.error
    self.assertIsInstance(failure, fleetsim.Error)
    self.assertEqual((failure.code, failure.name), (8, "io"))
    for call in (lambda: recorder.mark("late"), recorder.close, world.close):
      with self.assertRaises(fleetsim.Error) as caught:
        call()
      self.assertEqual((caught.exception.name, caught.exception.message), ("io", failure.message))
    with self.assertRaises(KeyError) as caught:
      with fleetsim.World.launch(godot=self.godot) as other:
        other.attach_recorder(self.blocked_recorder("blocked-again"))
        other.configure(config)
        other.reset(1, [(0, 0, 0)])
        raise KeyError("boom")
    self.assertEqual(caught.exception.args, ("boom",))
    if sys.version_info >= (3, 11):
      self.assertTrue(any("Closing the World also failed" in note for note in caught.exception.__notes__))
  def test_exception_in_with_block_propagates_and_stops_the_world(self):
    failure = ValueError("boom")
    with self.assertRaises(ValueError) as caught:
      with fleetsim.World.launch(godot=self.godot) as world:
        world.configure(fleetsim.Config.from_files(GENERATED / "test_room.json", SPEC, None, ["r"]))
        self.assertTrue(godot_processes())
        raise failure
    self.assertIs(caught.exception, failure)
    self.assertEqual(godot_processes(), [])
    with self.assertRaises(fleetsim.Error) as closed:
      world.reset(1, [(0, 0, 0)])
    self.assertEqual(closed.exception.name, "io")
    world.close()
  def test_two_worlds_on_two_threads(self):
    config = fleetsim.Config.from_files(GENERATED / "synthetic_ward.json", SPEC, A100_NOISE, ["r"])
    def run(_):
      with fleetsim.World.launch(godot=self.godot) as world:
        world.configure(config)
        rows = []
        for observation in [world.reset(3, [(1, 0, 0)])] + [world.step([(0.3, 0.2)]) for _ in range(20)]:
          robot = observation.robots[0]
          rows.append((robot.pose, robot.scan.ranges.tobytes(), robot.sensed.pose,
                       robot.sensed.scan.ranges.tobytes()))
        return rows
    with ThreadPoolExecutor(2) as pool:
      first, second = pool.map(run, range(2))
    self.assertEqual(len(first), 21)
    self.assertEqual(first, second)
