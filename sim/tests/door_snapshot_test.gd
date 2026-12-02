extends SceneTree

const Lidar = preload("res://sensors/lidar_kernel.gd")
const Loader = preload("res://world/map_loader.gd")

func _initialize():
  call_deferred("run")

func run():
  var args := OS.get_cmdline_user_args()
  var map: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[0]))
  var robot: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[1]))
  var loader := Loader.new()
  var loaded := loader.load_map(args[0])
  loader.free()
  var sensor := Lidar.new()
  if loaded != OK or sensor.configure(map, robot, ["r"]) != OK:
    quit(1)
    return
  await physics_frame
  var snapshot := {"robot_spec": robot, "ids": ["r"], "poses": PackedFloat64Array([-1.5, 0, 0])}
  var valid: bool = sensor.scan_batch(snapshot).is_empty()
  var original := PackedByteArray()
  for f in [0.5, 1.0, 0.0, 0.5]:
    snapshot["doors"] = {"gate": {"fraction": f}}
    var scans := sensor.scan_batch(snapshot)
    if scans.size() != 1:
      valid = false
      break
    var ranges: PackedFloat64Array = scans[0].ranges
    if f == 1.0:
      valid = valid and is_inf(ranges[1])
    elif f == 0.0:
      valid = valid and abs(ranges[1]-1.28) < 1e-5
    elif original.is_empty():
      original = ranges.to_byte_array()
    else:
      valid = valid and original == ranges.to_byte_array()
  sensor.close()
  if valid:
    print("DOOR_SNAPSHOT_PASS")
  quit(0 if valid else 1)
