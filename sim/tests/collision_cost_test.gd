extends SceneTree
## Runs one physics-step collision sweep per case and prints its contacts and evaluation count.

const Collision = preload("res://world/collision.gd")

func _initialize() -> void:
  var args := OS.get_cmdline_user_args()
  if args.size() != 6 or args[0] != "--map" or args[2] != "--robot" or args[4] != "--cases":
    push_error("Usage: -- --map <compiled-map.json> --robot <compiled-robot.json> --cases <cases.json>")
    quit(1)
    return
  var collision := Collision.new()
  if collision.configure(_read_json(args[1]), _read_json(args[3])) != OK:
    quit(1)
    return
  for test_case in _read_json(args[5]):
    var states := PackedFloat64Array(test_case["states"])
    var velocities := PackedFloat64Array(test_case["velocities"])
    var end_states := PackedFloat64Array(test_case["end_states"])
    var active := PackedByteArray()
    active.resize(velocities.size() / 2)
    active.fill(1)
    var result := collision.sweep(states, end_states, velocities, active, test_case["dt"])
    if result.is_empty():
      quit(1)
      return
    print("COLLISION_CASE %s" % JSON.stringify({"label": test_case["label"],
      "evaluations": result["evaluations"], "contacts": result["contacts"].size()}))
  quit(0)

func _read_json(path: String) -> Variant:
  return JSON.parse_string(FileAccess.get_file_as_string(path))
