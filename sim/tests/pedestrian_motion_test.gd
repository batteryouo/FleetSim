extends SceneTree
const Collision = preload("res://world/collision.gd")
const Lidar = preload("res://sensors/lidar_kernel.gd")

func _initialize() -> void:
  call_deferred("_run")
func _run() -> void:
  var args := OS.get_cmdline_user_args()
  var map: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[0]))
  var spec: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[1]))
  var collision := Collision.new()
  if collision.configure(map, spec) != OK:
    quit(1)
    return
  # The endpoints coincide, but the swinging leg reaches a stationary robot inside the step.
  var states := PackedFloat64Array([0.332 - 0.068, 0.1, 0])
  var leg := PackedFloat64Array([0, 0, 0, 0, 0.15, 0, 0, 0, TAU, 0.15, 1, 7])
  var result := collision.sweep(states, states, PackedFloat64Array([0, 0]), PackedByteArray([1]), 1, leg)
  if result["active"][0] != 0 or result["contacts"][0]["with"] != "pedestrian" or result["contacts"][0]["other"] != "pedestrian_7":
    push_error("A swinging leg reversed through a stationary robot without contact")
    quit(1)
    return
  for height in [0.85, 0.85001]:
    spec["body"]["z_min"] = height
    spec["body"]["z_max"] = height + 0.25
    collision.configure(map, spec)
    result = collision.sweep(states, states, PackedFloat64Array([0, 0]), PackedByteArray([1]), 1, leg)
    if (result["active"][0] == 0) != (height == 0.85):
      push_error("Leg collision uses incorrect closed height intervals")
      quit(1)
      return
  for height in [0.85, 0.85001]:
    spec["lidar"]["mount"]["z"] = height
    spec["lidar"]["beam_count"] = 3
    spec["lidar"]["angle_min"] = -0.01
    spec["lidar"]["angle_max"] = 0.01
    var lidar := Lidar.new()
    if lidar.configure(map, spec) != OK:
      quit(1)
      return
    await physics_frame
    var scans := lidar.scan_batch({"ids": ["r"], "poses": PackedFloat64Array([0, 0, 0]),
      "robot_spec": spec, "pedestrian_legs": PackedFloat64Array([2, 0])})
    var hit: bool = scans[0]["ranges"][1] < 2
    lidar.close()
    if hit != (height == 0.85):
      push_error("Leg lidar uses incorrect closed height intervals")
      quit(1)
      return
  print("PEDESTRIAN_MOTION_PASS")
  quit(0)
