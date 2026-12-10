extends Node3D

const Frames = preload("res://bridge/frames.gd")
const WALL_LAYER := 1
@export var map_path: String = ""
var _map_loaded := false
var _annotations: Array = []
var _id_pattern := RegEx.create_from_string("^[A-Za-z][A-Za-z0-9_]*$")

func _ready() -> void:
  if not map_path.is_empty():
    var status := load_map(map_path)
    if status != OK:
      get_tree().quit(1)

func load_map(path: String) -> Error:
  if _map_loaded:
    push_error("A map is already loaded")
    return ERR_ALREADY_IN_USE
  var file := FileAccess.open(path, FileAccess.READ)
  if file == null:
    push_error("Cannot open map: " + path)
    return ERR_FILE_CANT_OPEN
  var parser := JSON.new()
  if parser.parse(file.get_as_text()) != OK:
    push_error("Invalid map JSON: " + parser.get_error_message())
    return ERR_PARSE_ERROR
  var data = parser.data
  if not _valid_map(data):
    push_error("Expected a compiled v1/v2 REP-103 map with box primitives and valid annotations")
    return ERR_INVALID_DATA
  for primitive in data["primitives"]:
    var body := StaticBody3D.new()
    body.name = primitive["id"]
    body.collision_layer = WALL_LAYER
    var height := float(primitive["z_max"]) - float(primitive["z_min"])
    var center := [primitive["center"][0], primitive["center"][1], float(primitive["z_min"]) + height / 2.0]
    body.position = Frames.position_to_godot(center)
    body.rotation.y = Frames.yaw_to_godot(float(primitive["yaw"]))
    var shape := BoxShape3D.new()
    shape.size = Frames.size_to_godot([primitive["size"][0], primitive["size"][1], height])
    var collision := CollisionShape3D.new()
    collision.shape = shape
    body.add_child(collision)
    var visual := MeshInstance3D.new()
    var mesh := BoxMesh.new()
    mesh.size = shape.size
    visual.mesh = mesh
    body.add_child(visual)
    add_child(body)
  _annotations = data["annotations"].duplicate(true)
  _map_loaded = true
  return OK

func _valid_map(data: Variant) -> bool:
  if not data is Dictionary:
    return false
  if (data.get("version") != 1 and data.get("version") != 2) or data.get("frame") != "rep103":
    return false
  if not data.get("id") is String or not data.get("primitives") is Array:
    return false
  if data["primitives"].is_empty():
    return false
  var ids := {}
  for primitive in data["primitives"]:
    if not primitive is Dictionary or primitive.get("type") != "box":
      return false
    var id = primitive.get("id")
    if not id is String or _id_pattern.search(id) == null or ids.has(id):
      return false
    ids[id] = true
    if not _vector2_array(primitive.get("center")) or not _vector2_array(primitive.get("size")):
      return false
    for dimension in primitive["size"]:
      if dimension <= 0:
        return false
    if not _finite_number(primitive.get("yaw")):
      return false
    if not _finite_number(primitive.get("z_min")) or not _finite_number(primitive.get("z_max")):
      return false
    if primitive["z_max"] <= primitive["z_min"]:
      return false
    if primitive.has("estimated") and not primitive["estimated"] is bool:
      return false
  if not data.get("annotations") is Array:
    return false
  var rooms := {}
  for annotation in data["annotations"]:
    if not _valid_annotation(annotation) or ids.has(annotation["id"]):
      return false
    if annotation.has("motion") and data.version != 2:
      return false
    ids[annotation["id"]] = true
    if annotation["kind"] == "point":
      rooms[annotation["id"]] = true
  for annotation in data["annotations"]:
    if annotation["kind"] == "door" and annotation["room"] != null and not rooms.has(annotation["room"]):
      return false
  return true

func get_annotations() -> Array:
  return _annotations.duplicate(true)

func _valid_annotation(value: Variant) -> bool:
  if not value is Dictionary or not value.get("id") is String or _id_pattern.search(value["id"]) == null:
    return false
  var keys: Array
  match value.get("kind"):
    "point":
      keys = ["id", "kind", "label", "point", "nav_point"]
      if not value.get("label") is String or value["label"].is_empty() or not _vector2_array(value.get("point")) or not _vector2_array(value.get("nav_point")):
        return false
    "door":
      keys = ["id", "kind", "room", "center", "width", "yaw", "nav_point"]
      if value.has("motion"):
        if not _valid_motion(value.motion):
          return false
        keys.append("motion")
      # A door that belongs to no room, such as a corridor door, has a null room.
      var room: Variant = value.get("room")
      if not value.has("room") or (room != null and (not room is String or _id_pattern.search(room) == null)):
        return false
      if not _vector2_array(value.get("center")) or not _vector2_array(value.get("nav_point")):
        return false
      if not _finite_number(value.get("width")) or value["width"] <= 0 or not _finite_number(value.get("yaw")):
        return false
    "zone":
      keys = ["id", "kind", "label", "center", "size", "yaw"]
      if not value.get("label") is String or value["label"].is_empty() or not _vector2_array(value.get("center")) or not _vector2_array(value.get("size")):
        return false
      if value["size"][0] <= 0 or value["size"][1] <= 0 or not _finite_number(value.get("yaw")):
        return false
    _:
      return false
  return value.size() == keys.size()

func _valid_motion(motion: Variant) -> bool:
  if not motion is Dictionary or not motion.get("leaves") is Array:
    return false
  if motion.get("default_state") not in ["open", "closed"]:
    return false
  var counts := {"single_swing": [1], "double_swing": [2], "unequal_double": [2], "sliding": [1, 2]}
  if motion.leaves.size() not in counts.get(motion.get("kind"), []):
    return false
  for key in ["thickness", "height", "open_seconds", "close_seconds"]:
    if not _finite_number(motion.get(key)) or motion[key] <= 0:
      return false
  for leaf in motion.leaves:
    if not leaf is Dictionary or not _vector2_array(leaf.get("hinge")) or not _vector2_array(leaf.get("slide_offset")):
      return false
    if not _finite_number(leaf.get("closed_yaw")) or not _finite_number(leaf.get("turn")):
      return false
    if not _finite_number(leaf.get("width")) or leaf.width <= 0:
      return false
  return true

func _vector2_array(value: Variant) -> bool:
  if not value is Array or value.size() != 2:
    return false
  for component in value:
    if not _finite_number(component):
      return false
  return true

func _finite_number(value: Variant) -> bool:
  return (value is float or value is int) and is_finite(float(value))
