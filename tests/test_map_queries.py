"""Compares map queries through the C++ binding, the Python binding and the compiled map JSON itself."""
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

from assets.doors import DoorCompiler
from env.world import find_godot, load_json

ROOT = Path(__file__).resolve().parents[1]
GENERATED = ROOT / "sim" / "generated"
SPEC = GENERATED / "robots" / "a100.json"
WARD = GENERATED / "synthetic_ward.json"
ROOM = GENERATED / "test_room.json"
LIBRARY = Path(os.environ.get("FLEETSIM_LIBRARY", ROOT / "build" / "client" /
                              ("fleetsim.dll" if os.name == "nt" else "libfleetsim.so.0.1")))
if not LIBRARY.is_file():
  raise unittest.SkipTest("Build the fleetsim library in build/client or set FLEETSIM_LIBRARY")
os.environ["FLEETSIM_LIBRARY"] = str(LIBRARY)
sys.path.insert(0, str(ROOT / "python"))
import fleetsim  # noqa: E402

DUMP = Path(os.environ.get("FLEETSIM_MAP_DUMP",
                           LIBRARY.with_name("fleetsim_map_dump" + (".exe" if os.name == "nt" else ""))))
DOOR = "north1_door"
KINDS = {"point": 1, "door": 2, "zone": 3}
OTHER = 4
# The typed fields of each kind in docs/api.md; every other typed field is None in Python and empty in C.
FIELDS = {"point": {"label", "center", "nav_point"},
          "door": {"room", "center", "yaw", "width", "nav_point", "has_motion"},
          "zone": {"label", "center", "size", "yaw"}}
NON_ASCII_LABEL = "Nurse station \u00e9\u00e8 \u03b1\u03b2 \u2192 \U0001F3E5"

def strict(value):
  """A comparable form that keeps key order, int, float and bool types, and float bits."""
  if isinstance(value, dict):
    return ("dict", tuple((key, strict(item)) for key, item in value.items()))
  if isinstance(value, (list, tuple)):
    return ("list", tuple(strict(item) for item in value))
  if isinstance(value, float):
    return ("float", struct.pack("<d", value))
  return (type(value).__name__, value)

def bits(value):
  """Typed fields hold doubles, so a JSON integer compares as the float with the same value."""
  if value is None:
    return None
  if isinstance(value, (list, tuple)):
    return tuple(struct.pack("<d", float(item)) for item in value)
  return struct.pack("<d", float(value))

def floats(value) -> bool:
  if isinstance(value, tuple):
    return all(type(item) is float for item in value)
  return value is None or type(value) is float

def python_fields(item: dict) -> dict:
  kind = item["kind"]
  values = {"label": item.get("label"), "room": item.get("room"),
            "center": item.get("point" if kind == "point" else "center"), "size": item.get("size"),
            "yaw": item.get("yaw"), "width": item.get("width"), "nav_point": item.get("nav_point"),
            "has_motion": "motion" in item}
  return {key: value if key in FIELDS.get(kind, ()) else None for key, value in values.items()}

def default(value, empty):
  return empty if value is None else value

def view_fields(item: dict) -> dict:
  """The C view of an annotation: strings that do not apply are NULL and numbers 0."""
  fields = python_fields(item)
  return {"id": item["id"], "kind": KINDS.get(item["kind"], OTHER), "label": fields["label"],
          "room": fields["room"], "center": default(fields["center"], [0, 0]),
          "size": default(fields["size"], [0, 0]), "yaw": default(fields["yaw"], 0),
          "width": default(fields["width"], 0), "has_nav_point": fields["nav_point"] is not None,
          "nav_point": default(fields["nav_point"], [0, 0]), "has_motion": bool(fields["has_motion"])}

def primitive_fields(item: dict) -> dict:
  return {"id": item["id"], "center": item["center"], "size": item["size"], "yaw": item["yaw"],
          "z_min": item["z_min"], "z_max": item["z_max"], "kind": item.get("kind"),
          "lidar_transparent": item.get("lidar_transparent", False)}

def find(items: list, item_id: str) -> dict:
  return next(item for item in items if item["id"] == item_id)

def write(path: Path, data: dict, **options) -> Path:
  path.write_text(json.dumps(data, **options), encoding="utf-8")
  return path

class MapQueryTests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    if not DUMP.is_file():
      raise unittest.SkipTest("Build fleetsim_map_dump next to the library or set FLEETSIM_MAP_DUMP")
    cls.temporary = tempfile.TemporaryDirectory(prefix="fleetsim-maps-")
    cls.folder = Path(cls.temporary.name)
    motion = load_json(WARD)
    door = find(motion["annotations"], DOOR)
    door["motion"] = DoorCompiler().compile(door, dict(kind="single_swing",
      leaves=[dict(hinge=[5.42, 2.0], width=1.16, closed_yaw=0.0, swing=1)]))
    version1 = load_json(WARD)
    version1["version"] = 1
    find(version1["annotations"], "utility_door")["room"] = None
    text = load_json(WARD)
    find(text["annotations"], "nurse_station")["label"] = NON_ASCII_LABEL
    unknown = load_json(WARD)
    find(unknown["annotations"], "nurse_station")["comment"] = {"text": "kept", "values": [1, 2.5, None, True]}
    unknown["annotations"].append({"id": "lift_bank", "kind": "elevator", "label": "Lift bank", "center": [3, 4],
                                   "floors": [1, 2], "note": "a\0b"})
    find(unknown["primitives"], "rail_part0")["material"] = "glass"
    cls.world_maps = [WARD, ROOM, write(cls.folder / "motion.json", motion),
                      write(cls.folder / "version1.json", version1),
                      write(cls.folder / "non_ascii.json", text, ensure_ascii=False)]
    # The World's handling of unknown kinds and fields is not specified, so this map is read offline only.
    cls.unknown = write(cls.folder / "unknown.json", unknown)
    cls.maps = cls.world_maps + [cls.unknown]
  @classmethod
  def tearDownClass(cls):
    cls.temporary.cleanup()
  def dump(self, *arguments) -> dict:
    output = self.folder / "dump.json"
    process = subprocess.run([str(DUMP), str(output), *map(str, arguments)], capture_output=True, text=True,
                             timeout=300)
    self.assertEqual(process.returncode, 0, process.stderr)
    return json.loads(output.read_text(encoding="utf-8"))
  def assert_numbers(self, expected, actual, where: str):
    self.assertEqual(bits(expected), bits(actual), where)
  def assert_views(self, data: dict, dumped: dict, where: str):
    """Checks a C++ dump of every view against the map JSON."""
    self.assertEqual((dumped["id"], dumped["version"]), (data["id"], data["version"]), where)
    self.assertEqual([item["id"] for item in dumped["annotations"]], [item["id"] for item in data["annotations"]])
    for item, view in zip(data["annotations"], dumped["annotations"]):
      place, expected = f"{where} {item['id']}", view_fields(item)
      for key in ("id", "kind", "label", "room", "has_nav_point", "has_motion"):
        self.assertEqual(strict(expected[key]), strict(view[key]), f"{place}.{key}")
      for key in ("center", "size", "yaw", "width", "nav_point"):
        self.assert_numbers(expected[key], view[key], f"{place}.{key}")
      self.assertEqual(strict(json.loads(view["json"])), strict(item), f"{place}.json")
    for kind, code in list(KINDS.items()) + [(None, OTHER)]:
      expected = [item["id"] for item in data["annotations"] if KINDS.get(item["kind"], OTHER) == code]
      self.assertEqual(dumped["kinds"][str(code)], expected, f"{where} kind {kind or 'other'}")
    self.assertEqual([item["id"] for item in dumped["primitives"]], [item["id"] for item in data["primitives"]])
    for item, view in zip(data["primitives"], dumped["primitives"]):
      place, expected = f"{where} {item['id']}", primitive_fields(item)
      for key in ("id", "kind", "lidar_transparent"):
        self.assertEqual(strict(expected[key]), strict(view[key]), f"{place}.{key}")
      for key in ("center", "size", "yaw", "z_min", "z_max"):
        self.assert_numbers(expected[key], view[key], f"{place}.{key}")
      self.assertEqual(strict(json.loads(view["json"])), strict(item), f"{place}.json")
  def assert_python_map(self, data: dict, loaded: fleetsim.Map, where: str):
    """Checks a Python Map against the map JSON."""
    self.assertEqual((loaded.id, loaded.version), (data["id"], data["version"]), where)
    self.assertEqual([item.id for item in loaded.annotations], [item["id"] for item in data["annotations"]])
    for item, annotation in zip(data["annotations"], loaded.annotations):
      place, expected = f"{where} {item['id']}", python_fields(item)
      self.assertEqual(annotation.kind, item["kind"], place)
      for key in ("label", "room", "has_motion"):
        self.assertEqual(strict(expected[key]), strict(getattr(annotation, key)), f"{place}.{key}")
      for key in ("center", "size", "yaw", "width", "nav_point"):
        self.assert_numbers(expected[key], getattr(annotation, key), f"{place}.{key}")
        self.assertTrue(floats(getattr(annotation, key)), f"{place}.{key}")
      self.assertEqual(strict(annotation.data), strict(item), f"{place}.data")
      self.assertIs(loaded.find(item["id"]), annotation)
    for kind, group in (("point", loaded.points), ("door", loaded.doors), ("zone", loaded.zones)):
      self.assertEqual(list(group), [item["id"] for item in data["annotations"] if item["kind"] == kind], where)
    self.assertEqual([item.id for item in loaded.primitives], [item["id"] for item in data["primitives"]])
    for item, primitive in zip(data["primitives"], loaded.primitives):
      place, expected = f"{where} {item['id']}", primitive_fields(item)
      for key in ("kind", "lidar_transparent"):
        self.assertEqual(strict(expected[key]), strict(getattr(primitive, key)), f"{place}.{key}")
      for key in ("center", "size", "yaw", "z_min", "z_max"):
        self.assert_numbers(expected[key], getattr(primitive, key), f"{place}.{key}")
        self.assertTrue(floats(getattr(primitive, key)), f"{place}.{key}")
      self.assertEqual(strict(primitive.data), strict(item), f"{place}.data")
      self.assertIs(loaded.find_primitive(item["id"]), primitive)
  def test_loaded_maps_match_the_json(self):
    dumped = self.dump(*self.maps)
    self.assertEqual(len(dumped["maps"]), len(self.maps))
    for path, views in zip(self.maps, dumped["maps"]):
      with self.subTest(map=path.name):
        data = load_json(path)
        self.assert_views(data, views, path.name)
        self.assert_python_map(data, fleetsim.Map.load(path), path.name)
  def test_fixtures_cover_motion_versions_unknown_kinds_and_text(self):
    by_name = {path.stem: fleetsim.Map.load(path) for path in self.maps}
    self.assertEqual([door.id for door in by_name["motion"].doors.values() if door.has_motion], [DOOR])
    self.assertFalse(any(door.has_motion for door in by_name["synthetic_ward"].doors.values()))
    self.assertIn("motion", by_name["motion"].doors[DOOR].data)
    self.assertEqual(by_name["version1"].version, 1)
    self.assertEqual([door.id for door in by_name["version1"].doors.values() if door.room is None], ["utility_door"])
    self.assertEqual(by_name["non_ascii"].points["nurse_station"].label, NON_ASCII_LABEL)
    self.assertEqual(by_name["test_room"].annotations, ())
    unknown = by_name["unknown"]
    lift = unknown.find("lift_bank")
    self.assertEqual((lift.kind, lift.label, lift.center, lift.nav_point, lift.has_motion),
                     ("elevator", None, None, None, None))
    self.assertEqual((lift.data["note"], lift.data["floors"]), ("a\0b", [1, 2]))
    self.assertNotIn("lift_bank", {**unknown.points, **unknown.doors, **unknown.zones})
    self.assertEqual(unknown.points["nurse_station"].data["comment"]["values"], [1, 2.5, None, True])
    self.assertEqual(unknown.find_primitive("rail_part0").data["material"], "glass")
  def test_world_maps_match_the_json(self):
    try:
      godot = find_godot()
    except RuntimeError as error:
      self.skipTest(str(error))
    dumped = self.dump("--world", godot, SPEC, *self.world_maps)
    self.assertEqual((dumped["maps"], len(dumped["world"])), ([], len(self.world_maps)))
    for path, views in zip(self.world_maps, dumped["world"]):
      with self.subTest(map=path.name):
        self.assert_views(load_json(path), views, f"C++ World {path.name}")
    with fleetsim.World.launch(godot=godot) as world:
      for path in self.world_maps:
        with self.subTest(map=path.name):
          world.configure(fleetsim.Config.from_files(path, SPEC, None, ["r"]))
          self.assert_python_map(load_json(path), world.map(), f"Python World {path.name}")

class MalformedMapTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory(prefix="fleetsim-bad-maps-")
    self.addCleanup(temporary.cleanup)
    self.folder = Path(temporary.name)
  def rejected(self, text: str, *parts: str, name: str = "invalid_argument") -> fleetsim.Error:
    path = self.folder / "map.json"
    path.write_text(text, encoding="utf-8")
    with self.assertRaises(fleetsim.Error) as caught:
      fleetsim.Map.load(path)
    self.assertEqual(caught.exception.name, name)
    for part in parts:
      self.assertIn(part, caught.exception.message)
    return caught.exception
  def edited(self, change) -> str:
    data = load_json(WARD)
    change(data)
    return json.dumps(data)
  def test_unreadable_files_and_documents(self):
    with self.assertRaises(fleetsim.Error) as caught:
      fleetsim.Map.load(self.folder / "missing.json")
    self.assertEqual((caught.exception.code, caught.exception.name), (8, "io"))
    self.assertIn("missing.json", caught.exception.message)
    self.assertEqual(self.rejected("{not json", "Cannot parse map").code, 1)
    self.rejected("[1, 2]", "map: must be a JSON object")
    # The JSON parser rejects a number that overflows a double, so the message names the literal.
    self.rejected(self.edited(lambda data: find(data["annotations"], "spawn").update(yaw="HUGE"))
                  .replace('"HUGE"', "1e999"), "1e999")
    with self.assertRaises(ValueError):
      fleetsim.Map.load(str(WARD) + "\0.json")
  def test_map_fields(self):
    self.rejected(self.edited(lambda data: data.update(version=3)), "map: version must be 1 or 2")
    self.rejected(self.edited(lambda data: data.pop("frame")), "map: frame is missing")
    self.rejected(self.edited(lambda data: data.update(frame="godot")), 'map: frame must be "rep103"')
    self.rejected(self.edited(lambda data: data.update(primitives={})), "map: primitives must be an array")
    self.rejected(self.edited(lambda data: data.pop("annotations")), "map: annotations is missing")
  def test_annotation_fields(self):
    annotation = lambda data, item_id: find(data["annotations"], item_id)  # noqa: E731
    self.rejected(self.edited(lambda data: annotation(data, "nurse_station").pop("id")),
                  "annotations[0]: id is missing")
    self.rejected(self.edited(lambda data: annotation(data, "utility_door").pop("width")),
                  "(utility_door): width is missing")
    self.rejected(self.edited(lambda data: annotation(data, "utility_door").pop("room")),
                  "(utility_door): room is missing")
    self.rejected(self.edited(lambda data: annotation(data, "utility_door").update(room=7)),
                  "(utility_door): room must be a string or null")
    self.rejected(self.edited(lambda data: annotation(data, "spawn").update(size=[2])),
                  "(spawn): size must be two finite numbers")
    self.rejected(self.edited(lambda data: annotation(data, "nurse_station").update(label="nurse\0station")),
                  "annotations[0] (nurse_station): label must not contain NUL characters")
    self.rejected(self.edited(lambda data: annotation(data, "spawn").update(id="spawn\0zone")),
                  "annotations[", "]: id must not contain NUL characters")
    self.rejected(self.edited(lambda data: data["annotations"].append(dict(annotation(data, "spawn")))),
                  "(spawn): id is not unique")
  def test_primitive_fields(self):
    primitive = lambda data, item_id: find(data["primitives"], item_id)  # noqa: E731
    self.rejected(self.edited(lambda data: data["primitives"][0].pop("z_max")),
                  "primitives[0] (utility_outer): z_max is missing")
    self.rejected(self.edited(lambda data: primitive(data, "rail_part0").update(kind="static\0glass")),
                  "(rail_part0): kind must not contain NUL characters")
    self.rejected(self.edited(lambda data: primitive(data, "rail_part0").update(lidar_transparent=1)),
                  "(rail_part0): lidar_transparent must be a boolean")
    self.rejected(self.edited(lambda data: data["primitives"].append(dict(data["primitives"][0]))),
                  "(utility_outer): id is not unique")

if __name__ == "__main__":
  unittest.main()
