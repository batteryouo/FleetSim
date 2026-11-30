extends SceneTree
const Collision = preload("res://world/collision.gd")

func _initialize() -> void:
  var args := OS.get_cmdline_user_args()
  var map: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[0]))
  var spec: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[1]))
  var loader := Collision.new()
  if loader.configure(map, spec) != OK:
    quit(1)
    return
  var native: RefCounted = ClassDB.instantiate("CadencePedestrians")
  var robots := PackedFloat64Array([0, 0, 0])
  var active := PackedByteArray([1])
  if native.call("reset", 0, robots) or not native.call("advance", robots, active, 0.01).is_empty():
    push_error("An unconfigured pedestrian adapter must reject reset and advance")
    quit(1)
    return
  var forked: RefCounted = native.call("fork")
  if forked.call("reset", 0, robots):
    push_error("An unconfigured pedestrian fork must also reject reset")
    quit(1)
    return
  var invalid_maps := []
  var invalid: Dictionary = map.duplicate(true)
  invalid["primitives"][0] = 7
  invalid_maps.append(invalid)
  for size in [[0, 1], [-1, 1], [1, 0], [1, -1], [NAN, 1]]:
    invalid = map.duplicate(true)
    invalid["primitives"][0]["size"] = size
    invalid_maps.append(invalid)
  for height in [[1, 0], [1, 1], [0, INF]]:
    invalid = map.duplicate(true)
    invalid["primitives"][0]["z_min"] = height[0]
    invalid["primitives"][0]["z_max"] = height[1]
    invalid_maps.append(invalid)
  for candidate in invalid_maps:
    if native.call("configure", candidate, spec, {"count": 0}) != ERR_INVALID_PARAMETER:
      push_error("Malformed geometry was accepted by the native pedestrian adapter")
      quit(1)
      return
  var invalid_specs := []
  invalid = spec.duplicate(true)
  invalid["footprint"]["center"] = [0, 0]
  invalid_specs.append(invalid)
  for radius in [0, -1, NAN, INF]:
    invalid = spec.duplicate(true)
    invalid["footprint"]["radius"] = radius
    invalid_specs.append(invalid)
  for candidate in invalid_specs:
    if native.call("configure", map, candidate, {"count": 0}) != ERR_INVALID_PARAMETER:
      push_error("Malformed footprint was accepted by the native pedestrian adapter")
      quit(1)
      return
  if native.call("reset", 0, robots):
    push_error("A rejected configure must leave the adapter unconfigured")
    quit(1)
    return
  if native.call("configure", map, spec, {"count": 0}) != OK or not native.call("reset", 0, robots):
    push_error("Valid configure/reset failed after malformed inputs")
    quit(1)
    return
  print("PEDESTRIAN_BOUNDARY_PASS")
  quit(0)
