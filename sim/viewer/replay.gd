extends SceneTree
## Replays a recorded episode (docs/recording.md) in 3D with an incident timeline.
##
## Arguments after `--`: `--episode PATH` (an episodes/NNNNNN.msgpack file, required),
## `--time SECONDS` (start time, default 0), `--speed X` (default 1), `--paused`, and
## `--check PATH`, which writes a JSON snapshot of the scene at `--time` and exits.
## Subclasses can override `build_static` and `build_doors` to replace the primitive geometry.

const Codec = preload("../transport/msgpack.gd")
const Frames = preload("../bridge/frames.gd")
const LEAD := 3.0
const SPEEDS := [.1, .25, .5, 1.0, 2.0, 4.0, 8.0, 16.0]
const TALL := 1.5
const BODY_RADIUS := .2
const BODY_HEIGHT := 1.7
const LEG_RADIUS := .06
const LEG_HEIGHT := .85
const PALETTE := [Color(.15, .45, .9), Color(.95, .75, .1), Color(.1, .7, .7), Color(.8, .3, .7), Color(.4, .8, .2)]
const TERMINATED_COLOR := Color(.9, .15, .15)
const DOOR_COLOR := Color(.35, .55, .85)
const OBSTACLE_COLOR := Color(.32, .69, .39)
const BLOCKED_COLOR := Color(1, .55, .1)
const HELP := """Space  play / pause        Left / Right  step (Shift: 10 steps)
Up / Down  speed             N / P  next / previous incident
Home / End  start / end      Tab  follow next robot   F  free camera
C  top / orbit camera        L  lidar   T  trails   H  help
Mouse: wheel zoom, right drag pan (top) or orbit, click timeline to seek"""

var event_colors := {"collision": Color(.95, .2, .2), "termination": Color(.6, 0, 0),
  "door_blocked": Color(1, .6, .1), "door_unblocked": Color(.55, .55, .55), "mark": Color(.65, .35, .95)}
var incident_kinds := ["collision", "termination", "door_blocked", "mark"]
var episode_path := ""
var header := {}
var config := {}
var frames: Array = []
var events: Array = []
var period := .1
var duration := 0.0
var clock := 0.0
var speed_index := 3
var playing := true
var robot_ids: Array = []
var robot_specs := {}
var robot_tracks := {}
var robot_ends := {}
var pedestrian_ids: Array = []
var pedestrian_tracks := {}
var doors := {}
var door_tracks := {}
var door_blocked := {}
var bounds := Rect2()
var world: Node3D
var camera: Camera3D
var robot_nodes := {}
var robot_materials := {}
var leaf_nodes := {}
var obstacle_transforms := {}
var door_materials := {}
var pedestrian_bodies: MultiMeshInstance3D
var pedestrian_legs: MultiMeshInstance3D
var trail_mesh := ImmediateMesh.new()
var lidar_mesh := ImmediateMesh.new()
var line_material := StandardMaterial3D.new()
var show_lidar := true
var show_trails := true
var last_index := -1
var camera_mode := "top"
var follow := 0
var pivot := Vector3()
var zoom := 16.0
var orbit_yaw := 0.0
var orbit_pitch := -.9
var hud: Label
var event_list: Label
var help: Label
var timeline: Control

class Timeline extends Control:
  var viewer
  func _draw() -> void:
    var span: float = maxf(viewer.duration, 1e-6)
    draw_rect(Rect2(Vector2.ZERO, size), Color(0, 0, 0, .6))
    draw_rect(Rect2(0, size.y - 5, size.x * viewer.clock / span, 5), Color(.3, .6, 1))
    for event in viewer.events:
      var x: float = size.x * event["time"] / span
      draw_line(Vector2(x, 3), Vector2(x, size.y - 7), viewer.event_colors[event["kind"]], 2)
    var cursor: float = size.x * viewer.clock / span
    draw_line(Vector2(cursor, 0), Vector2(cursor, size.y), Color.WHITE, 2)
  func _gui_input(event: InputEvent) -> void:
    var press: bool = event is InputEventMouseButton and event.pressed and event.button_index == MOUSE_BUTTON_LEFT
    var drag: bool = event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_LEFT
    if press or drag:
      viewer.seek(clampf(event.position.x / size.x, 0, 1) * viewer.duration)
      accept_event()

class InputSink extends Node:
  var viewer
  func _unhandled_input(event: InputEvent) -> void:
    viewer.handle_input(event)

func _initialize() -> void:
  var options := {"episode": "", "time": "0", "speed": "1", "check": "", "paused": "false"}
  var args := OS.get_cmdline_user_args()
  var index := 0
  while index < args.size():
    var key := args[index].trim_prefix("--")
    if key == "paused":
      options["paused"] = "true"
      index += 1
      continue
    if not args[index].begins_with("--") or not options.has(key) or index + 1 >= args.size():
      fail("Unknown or incomplete option: " + args[index])
      return
    options[key] = args[index + 1]
    index += 2
  var problem := load_episode(options["episode"])
  if not problem.is_empty():
    fail(problem)
    return
  build_tracks()
  derive_events()
  world = Node3D.new()
  world.name = "Replay"
  root.add_child(world)
  build_environment()
  build_static()
  build_obstacles()
  compute_bounds()
  build_doors()
  build_agents()
  build_camera()
  clock = clampf(float(options["time"]), 0, duration)
  if not options["check"].is_empty():
    refresh()
    write_check(options["check"])
    quit()
    return
  playing = options["paused"] != "true"
  var wanted := float(options["speed"])
  for i in SPEEDS.size():
    if absf(SPEEDS[i] - wanted) < absf(SPEEDS[speed_index] - wanted):
      speed_index = i
  build_ui()
  root.title = "FleetSim replay - " + episode_path.get_file()
  refresh()

func fail(message: String) -> void:
  printerr(message)
  quit(1)

func load_episode(path: String) -> String:
  var episode := read_episode(path)
  if episode.has("error"):
    return episode["error"]
  episode_path = path
  header = episode["header"]
  frames = episode["frames"]
  config = episode["config"]
  period = float(config["physics_dt"]) * int(config["physics_steps_per_control"])
  duration = float(frames[-1]["time"])
  return ""

## Returns {header, frames, config} for an episodes/NNNNNN.msgpack file, or {error}. Frames keep
## the stored sparse door maps; a truncated final frame is dropped.
static func read_episode(path: String) -> Dictionary:
  if path.is_empty():
    return {"error": "Pass --episode PATH"}
  var bytes := FileAccess.get_file_as_bytes(path)
  if bytes.is_empty():
    return {"error": "Cannot read episode: " + path}
  var codec := Codec.new()
  var values := codec.decode_stream(bytes)
  if not codec.error.is_empty():
    return {"error": "Invalid episode %s: %s" % [path, codec.error]}
  if values.size() < 2 or not values[0] is Dictionary or values[0].get("format") != "fleetsim-episode":
    return {"error": "Not a recorded episode with at least one frame: " + path}
  if values[0].get("format_version") not in [1, 2, 3]:
    return {"error": "Unsupported episode format version in " + path}
  var config_path := path.get_base_dir().path_join("../configs/%s.msgpack" % values[0]["config"]).simplify_path()
  var config = codec.decode(FileAccess.get_file_as_bytes(config_path))
  if not config is Dictionary:
    return {"error": "Cannot read the episode configuration: " + config_path}
  return {"header": values[0], "frames": values.slice(1), "config": config}

func build_tracks() -> void:
  for robot in config["robots"]:
    robot_ids.append(robot["id"])
    robot_specs[robot["id"]] = config["robot_specs"][robot["spec"]]
  for id in robot_ids:
    var track := PackedFloat64Array()
    var last: Array = frames[0]["robots"][id]["pose"]
    var end := -1
    for i in frames.size():
      var data = frames[i]["robots"].get(id)
      if data != null:
        last = data["pose"]
        if data["terminated"] and end < 0:
          end = i
      track.append_array(PackedFloat64Array([last[0], last[1], last[2]]))
    robot_tracks[id] = track
    robot_ends[id] = end
  pedestrian_ids = frames[0].get("pedestrians", {}).keys()
  for id in pedestrian_ids:
    var track := PackedFloat64Array()
    for frame in frames:
      var data: Dictionary = frame["pedestrians"][id]
      var legs: Array = data["legs"]
      track.append_array(PackedFloat64Array([data["pose"][0], data["pose"][1], data["pose"][2], legs[0][0], legs[0][1], legs[1][0], legs[1][1]]))
    pedestrian_tracks[id] = track
  for annotation in config["map"]["annotations"]:
    if annotation.has("motion"):
      doors[annotation["id"]] = annotation
      var track := PackedFloat64Array()
      var blocked := PackedByteArray()
      var last: Dictionary = frames[0]["doors"][annotation["id"]]
      for frame in frames:
        last = frame["doors"].get(annotation["id"], last)
        track.append(float(last["fraction"]))
        blocked.append(1 if last["blocked"] else 0)
      door_tracks[annotation["id"]] = track
      door_blocked[annotation["id"]] = blocked

func derive_events() -> void:
  events = derive_incidents(frames)

## Only complete collision events become markers; other events stay in their frame unchanged.
static func _collision(event: Variant) -> bool:
  if not event is Dictionary or not event.get("type") is String or event["type"] != "collision":
    return false
  for key in ["robot", "with", "other"]:
    if not event.get(key) is String:
      return false
  return typeof(event.get("time")) in [TYPE_INT, TYPE_FLOAT]

## Mirrors the incident index of env/recording.py so truncated episodes still get markers. Frames
## list only doors whose state changed, which preserves blocked edges.
static func derive_incidents(frames: Array) -> Array:
  var result := []
  var blocked := {}
  var ended := {}
  var add := func(kind: String, step: int, time: float, robot, detail: String) -> void:
    result.append({"kind": kind, "step": step, "time": time, "robot": "" if robot == null else str(robot), "detail": detail})
  for frame in frames:
    var step: int = frame["step"]
    var time: float = frame["time"]
    for event in frame["events"]:
      if _collision(event):
        add.call("collision", step, event["time"], event["robot"], "%s %s" % [event["with"], event["other"]])
    for id in frame["robots"]:
      if frame["robots"][id]["terminated"] and not ended.has(id):
        ended[id] = true
        add.call("termination", step, time, id, "")
    for id in frame["doors"]:
      var now: bool = frame["doors"][id]["blocked"]
      if now != blocked.get(id, false):
        add.call("door_blocked" if now else "door_unblocked", step, time, "", id)
      blocked[id] = now
    for mark in frame.get("marks", []):
      add.call("mark", step, time, mark.get("robot", ""), mark["label"])
  result.sort_custom(func(a, b): return a["step"] < b["step"] or (a["step"] == b["step"] and a["time"] < b["time"]))
  return result

func build_environment() -> void:
  var environment := Environment.new()
  environment.background_mode = Environment.BG_COLOR
  environment.background_color = Color(.12, .13, .15)
  environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
  environment.ambient_light_color = Color.WHITE
  environment.ambient_light_energy = .55
  var holder := WorldEnvironment.new()
  holder.environment = environment
  world.add_child(holder)
  var sun := DirectionalLight3D.new()
  sun.rotation = Vector3(-1.0, -.5, 0)
  world.add_child(sun)
  line_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
  line_material.vertex_color_use_as_albedo = true
  for mesh in [trail_mesh, lidar_mesh]:
    var instance := MeshInstance3D.new()
    instance.mesh = mesh
    world.add_child(instance)

func build_static() -> void:
  var tall: Array[Transform3D] = []
  var low: Array[Transform3D] = []
  for primitive in config["map"]["primitives"]:
    var transform := box_transform(primitive["center"], primitive["size"], float(primitive["yaw"]),
      float(primitive["z_min"]), float(primitive["z_max"]))
    (tall if float(primitive["z_max"]) >= TALL else low).append(transform)
  add_boxes(tall, Color(.42, .45, .5))
  add_boxes(low, Color(.6, .5, .38))
  var ground := MeshInstance3D.new()
  var plane := PlaneMesh.new()
  plane.size = Vector2(bounds.size.y + 4, bounds.size.x + 4)
  ground.mesh = plane
  ground.material_override = material(Color(.84, .84, .82))
  var middle := bounds.get_center()
  ground.position = Frames.point_to_godot(middle.x, middle.y, -.005)
  world.add_child(ground)

## Covers the map primitives and everywhere robots and pedestrians went.
func compute_bounds() -> void:
  var points := PackedVector2Array()
  for primitive in config["map"]["primitives"]:
    var reach := Vector2(primitive["size"][0], primitive["size"][1]).length() / 2
    points.append(Vector2(primitive["center"][0] - reach, primitive["center"][1] - reach))
    points.append(Vector2(primitive["center"][0] + reach, primitive["center"][1] + reach))
  var to_rep103 := Frames.basis_to_godot().transposed()
  for parts in obstacle_transforms.values():
    for transform: Transform3D in parts:
      var center := to_rep103 * transform.origin
      var shape := (to_rep103 * transform.basis.get_scale()).abs()
      var reach := Vector2(shape.x, shape.y).length() / 2
      points.append(Vector2(center.x - reach, center.y - reach))
      points.append(Vector2(center.x + reach, center.y + reach))
  for tracks in [robot_tracks, pedestrian_tracks]:
    var width := 3 if tracks == robot_tracks else 7
    for id in tracks:
      var track: PackedFloat64Array = tracks[id]
      for i in range(0, track.size(), width):
        points.append(Vector2(track[i], track[i + 1]))
  bounds = Rect2(points[0], Vector2.ZERO)
  for point in points:
    bounds = bounds.expand(point)

func box_transform(center: Array, size: Array, yaw: float, z_min: float, z_max: float) -> Transform3D:
  var height := z_max - z_min
  var basis := Basis(Vector3.UP, yaw) * Basis.from_scale(Frames.size_to_godot([size[0], size[1], height]))
  return Transform3D(basis, Frames.point_to_godot(center[0], center[1], z_min + height / 2))

func add_boxes(transforms: Array[Transform3D], color: Color) -> void:
  if transforms.is_empty():
    return
  var multimesh := MultiMesh.new()
  multimesh.transform_format = MultiMesh.TRANSFORM_3D
  multimesh.mesh = BoxMesh.new()
  multimesh.instance_count = transforms.size()
  for i in transforms.size():
    multimesh.set_instance_transform(i, transforms[i])
  var instance := MultiMeshInstance3D.new()
  instance.multimesh = multimesh
  instance.material_override = material(color)
  world.add_child(instance)

func build_obstacles() -> void:
  var catalog: Dictionary = config.get("obstacles", {}).get("catalog", {})
  var obstacles: Dictionary = frames[0].get("obstacles", {})
  var transforms: Array[Transform3D] = []
  for id in obstacles:
    var data: Dictionary = obstacles[id]
    var pose: Array = data["pose"]
    var yaw := float(pose[2])
    var parts: Array[Transform3D] = []
    for part in catalog[data["type"]]["parts"]:
      var center := Vector2(float(part["center"][0]), float(part["center"][1])).rotated(yaw)
      parts.append(box_transform([float(pose[0]) + center.x, float(pose[1]) + center.y],
        part["size"], yaw + float(part["yaw"]), float(part["z_min"]), float(part["z_max"])))
    obstacle_transforms[id] = parts
    transforms.append_array(parts)
  if not transforms.is_empty():
    add_boxes(transforms, OBSTACLE_COLOR)

func build_doors() -> void:
  for id in doors:
    var motion: Dictionary = doors[id]["motion"]
    door_materials[id] = material(DOOR_COLOR)
    leaf_nodes[id] = []
    for leaf in motion["leaves"]:
      var node := MeshInstance3D.new()
      var box := BoxMesh.new()
      box.size = Frames.size_to_godot([leaf["width"], motion["thickness"], motion["height"]])
      node.mesh = box
      node.material_override = door_materials[id]
      world.add_child(node)
      leaf_nodes[id].append(node)

func leaf_transform(leaf: Dictionary, height: float, fraction: float) -> Transform3D:
  var angle := float(leaf["closed_yaw"]) + float(leaf.get("turn", 0.0)) * fraction
  var offset: Array = leaf.get("slide_offset", [0, 0])
  var hinge := Vector2(leaf["hinge"][0], leaf["hinge"][1]) + Vector2(offset[0], offset[1]) * fraction
  var center := hinge + Vector2(cos(angle), sin(angle)) * float(leaf["width"]) / 2
  return Transform3D(Basis(Vector3.UP, angle), Frames.point_to_godot(center.x, center.y, height / 2))

func build_agents() -> void:
  for i in robot_ids.size():
    var id = robot_ids[i]
    var spec: Dictionary = robot_specs[id]
    var radius := float(spec["footprint"]["radius"])
    var offset: Dictionary = spec["footprint"]["center"]
    var height := maxf(float(spec["body"]["z_max"]) - float(spec["body"]["z_min"]), .15)
    var node := Node3D.new()
    node.name = "Robot_" + str(id)
    robot_materials[id] = material(PALETTE[i % PALETTE.size()])
    var body := MeshInstance3D.new()
    var cylinder := CylinderMesh.new()
    cylinder.top_radius = radius
    cylinder.bottom_radius = radius
    cylinder.height = height
    body.mesh = cylinder
    body.material_override = robot_materials[id]
    body.position = Frames.point_to_godot(offset["x"], offset["y"], float(spec["body"]["z_min"]) + height / 2)
    node.add_child(body)
    var nose := MeshInstance3D.new()
    var box := BoxMesh.new()
    box.size = Frames.size_to_godot([radius * .7, .06, .04])
    nose.mesh = box
    nose.material_override = material(Color.WHITE)
    nose.position = Frames.point_to_godot(float(offset["x"]) + radius * .55, offset["y"], float(spec["body"]["z_min"]) + height + .02)
    node.add_child(nose)
    var label := Label3D.new()
    label.text = str(id)
    label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
    label.no_depth_test = true
    label.pixel_size = .006
    label.position = Vector3(0, height + .5, 0)
    node.add_child(label)
    world.add_child(node)
    robot_nodes[id] = node
  for event in events:
    if event["kind"] == "collision" and robot_tracks.has(event["robot"]):
      var track: PackedFloat64Array = robot_tracks[event["robot"]]
      var marker := MeshInstance3D.new()
      var sphere := SphereMesh.new()
      sphere.radius = .12
      sphere.height = .24
      marker.mesh = sphere
      marker.material_override = material(event_colors["collision"])
      marker.position = Frames.point_to_godot(track[3 * event["step"]], track[3 * event["step"] + 1], .6)
      world.add_child(marker)
  pedestrian_bodies = pedestrian_layer(CapsuleMesh.new(), pedestrian_ids.size(), Color(.3, .68, .42))
  pedestrian_bodies.multimesh.mesh.radius = BODY_RADIUS
  pedestrian_bodies.multimesh.mesh.height = BODY_HEIGHT
  var leg := CylinderMesh.new()
  leg.top_radius = LEG_RADIUS
  leg.bottom_radius = LEG_RADIUS
  leg.height = LEG_HEIGHT
  pedestrian_legs = pedestrian_layer(leg, 2 * pedestrian_ids.size(), Color(.15, .35, .2))

func pedestrian_layer(mesh: Mesh, count: int, color: Color) -> MultiMeshInstance3D:
  var multimesh := MultiMesh.new()
  multimesh.transform_format = MultiMesh.TRANSFORM_3D
  multimesh.mesh = mesh
  multimesh.instance_count = count
  var instance := MultiMeshInstance3D.new()
  instance.multimesh = multimesh
  instance.material_override = material(color)
  world.add_child(instance)
  return instance

func material(color: Color) -> StandardMaterial3D:
  var result := StandardMaterial3D.new()
  result.albedo_color = color
  return result

func build_camera() -> void:
  camera = Camera3D.new()
  camera.far = 400
  world.add_child(camera)
  camera.current = true
  zoom = 16.0
  if robot_ids.is_empty():
    follow = -1
    pivot = Frames.point_to_godot(bounds.get_center().x, bounds.get_center().y, 0)

func build_ui() -> void:
  var sink := InputSink.new()
  sink.viewer = self
  root.add_child(sink)
  var layer := CanvasLayer.new()
  root.add_child(layer)
  hud = overlay_label(layer, Vector2(10, 10))
  event_list = overlay_label(layer, Vector2(10, 10))
  event_list.set_anchors_and_offsets_preset(Control.PRESET_TOP_RIGHT)
  event_list.grow_horizontal = Control.GROW_DIRECTION_BEGIN
  event_list.offset_right = -10
  event_list.offset_top = 10
  event_list.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
  help = overlay_label(layer, Vector2(10, 10))
  help.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_LEFT)
  help.grow_vertical = Control.GROW_DIRECTION_BEGIN
  help.offset_bottom = -44
  help.offset_left = 10
  help.text = HELP
  help.visible = false
  timeline = Timeline.new()
  timeline.viewer = self
  timeline.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_WIDE)
  timeline.offset_top = -34
  timeline.offset_left = 10
  timeline.offset_right = -10
  timeline.offset_bottom = -6
  layer.add_child(timeline)

func overlay_label(layer: CanvasLayer, at: Vector2) -> Label:
  var label := Label.new()
  label.position = at
  label.mouse_filter = Control.MOUSE_FILTER_IGNORE
  label.add_theme_font_size_override("font_size", 15)
  label.add_theme_color_override("font_outline_color", Color.BLACK)
  label.add_theme_constant_override("outline_size", 5)
  layer.add_child(label)
  return label

func _process(delta: float) -> bool:
  if frames.is_empty() or hud == null:
    return false
  if playing:
    clock += delta * SPEEDS[speed_index]
    if clock >= duration:
      clock = duration
      playing = false
  refresh()
  return false

func seek(time: float) -> void:
  clock = clampf(time, 0, duration)

## Interpolates `width` values per frame at fractional frame `at`; `angles` are indices to wrap.
func sample(track: PackedFloat64Array, width: int, at: float, angles: Array = []) -> PackedFloat64Array:
  var i := mini(int(at), maxi(frames.size() - 2, 0))
  var blend := clampf(at - i, 0, 1) if frames.size() > 1 else 0.0
  var j := mini(i + 1, frames.size() - 1)
  var result := PackedFloat64Array()
  result.resize(width)
  for k in width:
    var a := track[i * width + k]
    var b := track[j * width + k]
    result[k] = lerp_angle(a, b, blend) if k in angles else lerpf(a, b, blend)
  return result

func refresh() -> void:
  var at := clampf(clock / period, 0, frames.size() - 1)
  var index := int(at)
  for id in robot_ids:
    var pose := sample(robot_tracks[id], 3, at, [2])
    robot_nodes[id].transform = Transform3D(Basis(Vector3.UP, pose[2]), Frames.point_to_godot(pose[0], pose[1], 0))
    var ended: int = robot_ends[id]
    robot_materials[id].albedo_color = TERMINATED_COLOR if ended >= 0 and at >= ended else PALETTE[robot_ids.find(id) % PALETTE.size()]
  for i in pedestrian_ids.size():
    var state := sample(pedestrian_tracks[pedestrian_ids[i]], 7, at, [2])
    pedestrian_bodies.multimesh.set_instance_transform(i, Transform3D(Basis(Vector3.UP, state[2]),
      Frames.point_to_godot(state[0], state[1], BODY_HEIGHT / 2)))
    for leg in 2:
      pedestrian_legs.multimesh.set_instance_transform(2 * i + leg, Transform3D(Basis(),
        Frames.point_to_godot(state[3 + 2 * leg], state[4 + 2 * leg], LEG_HEIGHT / 2)))
  for id in doors:
    var motion: Dictionary = doors[id]["motion"]
    var fraction := sample(door_tracks[id], 1, at)[0]
    for k in leaf_nodes[id].size():
      leaf_nodes[id][k].transform = leaf_transform(motion["leaves"][k], float(motion["height"]), fraction)
    door_materials[id].albedo_color = BLOCKED_COLOR if door_blocked[id][index] else DOOR_COLOR
  if index != last_index:
    last_index = index
    draw_trails(index)
    draw_lidar(index)
  update_camera()
  if hud != null:
    update_overlay(index)

func draw_trails(index: int) -> void:
  trail_mesh.clear_surfaces()
  if not show_trails or index < 1:
    return
  trail_mesh.surface_begin(Mesh.PRIMITIVE_LINES, line_material)
  for r in robot_ids.size():
    var track: PackedFloat64Array = robot_tracks[robot_ids[r]]
    trail_mesh.surface_set_color(PALETTE[r % PALETTE.size()])
    for i in index:
      trail_mesh.surface_add_vertex(Frames.point_to_godot(track[3 * i], track[3 * i + 1], .03))
      trail_mesh.surface_add_vertex(Frames.point_to_godot(track[3 * i + 3], track[3 * i + 4], .03))
  trail_mesh.surface_end()

func draw_lidar(index: int) -> void:
  lidar_mesh.clear_surfaces()
  if not show_lidar:
    return
  var started := false
  for id in robot_ids:
    var data = frames[index]["robots"].get(id)
    if data == null or not data.has("scan"):
      continue
    if not started:
      lidar_mesh.surface_begin(Mesh.PRIMITIVE_LINES, line_material)
      lidar_mesh.surface_set_color(Color(1, .2, .2, 1))
      started = true
    var scan: Dictionary = data["scan"]
    var mount: Dictionary = robot_specs[id]["lidar"]["mount"]
    var pose: Array = data["pose"]
    var heading := float(pose[2])
    var origin := Vector2(pose[0], pose[1]) + Vector2(mount["x"], mount["y"]).rotated(heading)
    var ranges: PackedFloat64Array = scan["ranges"].to_float64_array()
    for k in ranges.size():
      var distance := ranges[k]
      if not is_finite(distance) or distance > float(scan["range_max"]):
        continue
      var hit := origin + Vector2.from_angle(heading + float(mount["yaw"]) + float(scan["angle_min"]) + k * float(scan["angle_increment"])) * distance
      for arm in [Vector2(.05, .05), Vector2(.05, -.05)]:
        lidar_mesh.surface_add_vertex(Frames.point_to_godot(hit.x - arm.x, hit.y - arm.y, float(mount["z"])))
        lidar_mesh.surface_add_vertex(Frames.point_to_godot(hit.x + arm.x, hit.y + arm.y, float(mount["z"])))
  if started:
    lidar_mesh.surface_end()

func update_camera() -> void:
  if follow >= 0 and follow < robot_ids.size():
    pivot = robot_nodes[robot_ids[follow]].position
  if camera_mode == "top":
    camera.projection = Camera3D.PROJECTION_ORTHOGONAL
    camera.size = zoom
    camera.look_at_from_position(pivot + Vector3(0, 80, 0), pivot, Vector3(-1, 0, 0))
  else:
    camera.projection = Camera3D.PROJECTION_PERSPECTIVE
    camera.fov = 55
    var direction := Vector3(0, 0, 1).rotated(Vector3.RIGHT, orbit_pitch).rotated(Vector3.UP, orbit_yaw)
    camera.look_at_from_position(pivot + direction * zoom, pivot, Vector3.UP)

func update_overlay(index: int) -> void:
  var frame: Dictionary = frames[index]
  var lines := ["%s   seed %d   config %s" % [episode_path.get_file(), header["seed"], header["config"]],
    "t %.1f / %.1f s   step %d / %d   speed %sx   %s" % [clock, duration, frame["step"], frames[-1]["step"],
      str(SPEEDS[speed_index]), "playing" if playing else "paused"],
    "camera %s   follow %s" % [camera_mode, robot_ids[follow] if follow >= 0 else "free"]]
  for id in robot_ids:
    var data = frame["robots"].get(id)
    var ended: int = robot_ends[id]
    if data == null or (ended >= 0 and index >= ended):
      lines.append("%s  terminated at %.1f s" % [id, frames[ended]["time"]])
    else:
      lines.append("%s  v %.2f  w %.2f" % [id, data["velocity"][0], data["velocity"][1]])
  var blocked := doors.keys().filter(func(id): return door_blocked[id][index] == 1).size()
  lines.append("pedestrians %d   doors %d (%d blocked)   H help" % [pedestrian_ids.size(), doors.size(), blocked])
  hud.text = "\n".join(lines)
  var shown := []
  var next = next_incident(1)
  for event in events:
    var marker := ">" if next != null and event == next else " "
    shown.append("%s %6.1f s  %s %s %s" % [marker, event["time"], event["kind"], event["robot"], event["detail"]])
  var first := 0
  if next != null:
    first = clampi(events.find(next) - 6, 0, maxi(events.size() - 14, 0))
  event_list.text = "incidents (N / P)\n" + "\n".join(shown.slice(first, first + 14)) if not events.is_empty() else "no incidents"
  timeline.queue_redraw()

## Returns the first incident after (direction 1) or before (-1) the current lead-adjusted time.
func next_incident(direction: int):
  var found = null
  for event in events:
    if not event["kind"] in incident_kinds:
      continue
    var target: float = event["time"] - LEAD
    if direction > 0 and target > clock + .05:
      return event
    if direction < 0 and target < clock - .05:
      found = event
  return found

func handle_input(event: InputEvent) -> void:
  if event is InputEventKey and event.pressed:
    var steps := 10 if event.shift_pressed else 1
    match event.keycode:
      KEY_SPACE:
        playing = not playing
        if playing and clock >= duration:
          clock = 0
      KEY_RIGHT:
        playing = false
        seek(snappedf(clock, period) + steps * period)
      KEY_LEFT:
        playing = false
        seek(snappedf(clock, period) - steps * period)
      KEY_UP:
        speed_index = mini(speed_index + 1, SPEEDS.size() - 1)
      KEY_DOWN:
        speed_index = maxi(speed_index - 1, 0)
      KEY_N, KEY_P:
        var target = next_incident(1 if event.keycode == KEY_N else -1)
        if target != null:
          seek(target["time"] - LEAD)
          playing = true
          var robot_index: int = robot_ids.find(target["robot"])
          if robot_index >= 0:
            follow = robot_index
      KEY_HOME:
        seek(0)
      KEY_END:
        seek(duration)
      KEY_TAB:
        follow = (follow + 1) % robot_ids.size() if not robot_ids.is_empty() else -1
      KEY_F:
        follow = -1
      KEY_C:
        camera_mode = "orbit" if camera_mode == "top" else "top"
      KEY_L:
        show_lidar = not show_lidar
        last_index = -1
      KEY_T:
        show_trails = not show_trails
        last_index = -1
      KEY_H:
        help.visible = not help.visible
  elif event is InputEventMouseButton and event.pressed:
    if event.button_index == MOUSE_BUTTON_WHEEL_UP:
      zoom = maxf(zoom * .9, 2)
    elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
      zoom = minf(zoom * 1.1, 300)
  elif event is InputEventMouseMotion and event.button_mask & MOUSE_BUTTON_MASK_RIGHT:
    if camera_mode == "top":
      follow = -1
      var scale := zoom / float(root.size.y)
      pivot += Vector3(0, 0, 1) * event.relative.x * scale + Vector3(-1, 0, 0) * event.relative.y * scale
    else:
      orbit_yaw -= event.relative.x * .006
      orbit_pitch = clampf(orbit_pitch - event.relative.y * .006, -1.5, -.1)

func write_check(path: String) -> void:
  var robots := {}
  for id in robot_ids:
    var node: Node3D = robot_nodes[id]
    robots[id] = {"x": -node.position.z, "y": -node.position.x, "yaw": node.rotation.y}
  var leaves := {}
  for id in doors:
    leaves[id] = leaf_nodes[id].map(func(node): return [-node.position.z, -node.position.x, node.rotation.y])
  var pedestrians := {}
  var at := clampf(clock / period, 0, frames.size() - 1)
  for id in pedestrian_ids:
    var state := sample(pedestrian_tracks[id], 7, at, [2])
    pedestrians[id] = [state[0], state[1]]
  var obstacles := {}
  var to_rep103 := Frames.basis_to_godot().transposed()
  for id in obstacle_transforms:
    var parts := []
    for transform: Transform3D in obstacle_transforms[id]:
      var center := to_rep103 * transform.origin
      var shape := (to_rep103 * transform.basis.get_scale()).abs()
      parts.append({"center": [center.x, center.y, center.z], "size": [shape.x, shape.y, shape.z],
        "yaw": transform.basis.orthonormalized().get_euler().y})
    obstacles[id] = parts
  var snapshot := {"frames": frames.size(), "duration": duration, "period": period, "clock": clock,
    "primitives": config["map"]["primitives"].size(), "robots": robots, "leaves": leaves,
    "pedestrians": pedestrians, "events": events, "obstacles": obstacles}
  FileAccess.open(path, FileAccess.WRITE).store_string(JSON.stringify(snapshot))
