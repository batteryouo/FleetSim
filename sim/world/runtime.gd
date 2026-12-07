extends RefCounted
## Lockstep World behind protocol version 5; see docs/protocol.md.
##
## `handle(request)` takes one decoded request dictionary and returns the reply dictionary. It
## owns no transport or clock. A rejected request returns an error reply and leaves
## the configuration and episode state unchanged. `closed` becomes true after a close request.
## A robot that collides is terminated and stays at its contact pose as an obstacle.

const PROTOCOL_VERSION := 5
const Collision = preload("res://world/collision.gd")
const Kinematics = preload("res://robots/kinematics.gd")
const Lidar = preload("res://sensors/lidar_kernel.gd")
const Pedestrians = preload("res://world/pedestrians.gd")
const MAP_VERSION := 2
const ROBOT_VERSION := 1
var closed := false
var _id_pattern := RegEx.create_from_string("^[A-Za-z][A-Za-z0-9_]*$")
var _lidar: RefCounted
var _collision: RefCounted
var _pedestrians: RefCounted
var _doors: RefCounted
var _obstacles: RefCounted
var _obstacle_layout := {}
var _observe_pedestrians := false
var _spec := {}
var _ids: Array[String] = []
var _physics_dt := 0.0
var _substeps := 0
var _seed := -1
var _step := 0
var _states := PackedFloat64Array()
var _velocities := PackedFloat64Array()
var _active := PackedByteArray()

func handle(request: Variant) -> Dictionary:
  if not request is Dictionary:
    return _error("malformed", "A request must be a map")
  if typeof(request.get("protocol")) != TYPE_INT or request["protocol"] != PROTOCOL_VERSION:
    return _error("protocol_version", "This World speaks protocol version %d" % PROTOCOL_VERSION)
  match request.get("type"):
    "configure":
      return await _configure(request)
    "reset", "step":
      var reply := _reset(request) if request.type == "reset" else _step_world(request)
      if reply.type == "error" and _doors != null:
        if request.type == "reset" and _obstacles != null:
          _collision.set_episode(_doors, _obstacles, _obstacle_layout)
        else:
          _collision.set_doors(_doors)
      return reply
    "close":
      var problem := _fields(request, [])
      if not problem.is_empty():
        return _error("invalid_argument", problem)
      close()
      closed = true
      return _reply("close")
  return _error("unknown_type", "Unknown request type: %s" % [request.get("type")])

func error_reply(code: String, message: String) -> Dictionary:
  return _error(code, message)

func close() -> void:
  if _lidar != null:
    _lidar.close()
    _lidar = null
  _collision = null
  _doors = null
  _obstacles = null
  _obstacle_layout = {}
  _pedestrians = null
  _spec = {}
  _ids.clear()
  _seed = -1

func _configure(request: Dictionary) -> Dictionary:
  var problem := _fields(request, ["map", "robot_specs", "robots", "physics_dt", "physics_steps_per_control"],
    ["pedestrians", "obstacles"])
  if not problem.is_empty():
    return _error("invalid_argument", problem)
  var map = request["map"]
  var specs = request["robot_specs"]
  var robots = request["robots"]
  var dt = request["physics_dt"]
  var substeps = request["physics_steps_per_control"]
  var pedestrian_options = request.get("pedestrians", {"count": 0})
  if not pedestrian_options is Dictionary:
    return _error("invalid_argument", "pedestrians must be a map")
  if request.has("obstacles") and not request["obstacles"] is Dictionary:
    return _error("invalid_argument", "obstacles must be a map")
  if not map is Dictionary or map.get("version") not in [1, MAP_VERSION] or map.get("frame") != "rep103":
    return _error("invalid_argument", "map must be a compiled version %d REP-103 map" % MAP_VERSION)
  if not specs is Dictionary or specs.is_empty():
    return _error("invalid_argument", "robot_specs must map spec names to compiled robot specs")
  for name in specs:
    var spec = specs[name]
    if not name is String or not spec is Dictionary or spec.get("version") != ROBOT_VERSION or spec.get("frame") != "rep103":
      return _error("invalid_argument", "Each robot spec must be a compiled version %d REP-103 spec" % ROBOT_VERSION)
  if not robots is Array or robots.is_empty():
    return _error("invalid_argument", "robots must be a non-empty array")
  var ids: Array[String] = []
  var spec_names := {}
  for robot in robots:
    if not robot is Dictionary or robot.size() != 2 or not robot.get("id") is String or not robot.get("spec") is String:
      return _error("invalid_argument", "Each robot must be {id, spec} with string values")
    if _id_pattern.search(robot["id"]) == null or robot["id"] in ids:
      return _error("invalid_argument", "Robot ids must be unique identifiers: %s" % robot["id"])
    if not specs.has(robot["spec"]):
      return _error("invalid_argument", "Unknown robot spec: %s" % robot["spec"])
    ids.append(robot["id"])
    spec_names[robot["spec"]] = true
  if spec_names.size() != 1:
    return _error("unsupported", "All robots must share one robot spec in protocol version %d" % PROTOCOL_VERSION)
  if not _finite_number(dt) or dt <= 0:
    return _error("invalid_argument", "physics_dt must be a finite positive number")
  if typeof(substeps) != TYPE_INT or substeps < 1:
    return _error("invalid_argument", "physics_steps_per_control must be a positive integer")
  var spec: Dictionary = specs[spec_names.keys()[0]]
  if Kinematics.advance(PackedFloat64Array(), PackedFloat64Array(), PackedFloat64Array(), float(dt), spec).is_empty():
    return _error("invalid_argument", "The robot spec's motion limits or physics_dt were rejected")
  var lidar := Lidar.new()
  if not request.has("obstacles") and lidar.configure(map, spec, ids) != OK:
    return _error("invalid_argument", lidar.error())
  var doors: RefCounted = ClassDB.instantiate("CadenceDoors")
  problem = doors.configure(map)
  if not problem.is_empty():
    lidar.close()
    return _error("invalid_argument", problem)
  var obstacles: RefCounted
  var obstacle_shapes := []
  if request.has("obstacles"):
    obstacles = ClassDB.instantiate("CadenceObstacles")
    problem = obstacles.configure(map, spec, doors, request["obstacles"])
    if not problem.is_empty():
      return _error("invalid_argument", problem)
    if obstacles.is_empty():
      obstacles = null
    else:
      obstacle_shapes = obstacles.lidar_shapes()
  if request.has("obstacles") and lidar.configure(map, spec, ids, obstacle_shapes) != OK:
    return _error("invalid_argument", lidar.error())
  var collision := Collision.new()
  if collision.configure(map, spec) != OK:
    lidar.close()
    return _error("invalid_argument", "Collision checking rejected the map or robot spec")
  var pedestrians := Pedestrians.new()
  if pedestrians.configure(map, spec, pedestrian_options) != OK:
    lidar.close()
    return _error("invalid_argument", pedestrians.error())
  await (Engine.get_main_loop() as SceneTree).physics_frame
  close()
  _lidar = lidar
  _collision = collision
  _doors = doors
  _obstacles = obstacles
  _pedestrians = pedestrians
  _observe_pedestrians = pedestrian_options.get("observe", false)
  _spec = spec
  _ids = ids
  _physics_dt = float(dt)
  _substeps = substeps
  var reply := _reply("configure")
  reply["robots"] = ids.duplicate()
  reply["physics_dt"] = _physics_dt
  reply["physics_steps_per_control"] = _substeps
  reply["control_period"] = _control_period()
  return reply

func _reset(request: Dictionary) -> Dictionary:
  var problem := _fields(request, ["seed", "poses"], ["doors", "obstacles"])
  if not problem.is_empty():
    return _error("invalid_argument", problem)
  if _lidar == null:
    return _error("invalid_state", "Configure the World before reset")
  if typeof(request["seed"]) != TYPE_INT or request["seed"] < 0:
    return _error("invalid_argument", "seed must be a non-negative 64-bit integer")
  var states = _per_robot(request["poses"], 3, _all_active())
  if states is String:
    return _error("invalid_argument", "poses: " + states)
  var doors: RefCounted = _doors.fork()
  problem = _door_commands(doors, request, true)
  if not problem.is_empty():
    return _error("invalid_argument", problem)
  if _obstacles != null:
    _collision.set_episode(doors, _obstacles, {})
  else:
    _collision.set_doors(doors)
  var contacts: Array = _collision.contacts(states)
  if not contacts.is_empty():
    var contact: Dictionary = contacts[0]
    return _error("invalid_argument", "poses: %s starts in contact with %s" % [_ids[contact["robot"]], _other(contact)])
  var explicit: Variant = request.get("obstacles", {})
  if not explicit is Dictionary or (_obstacles == null and not explicit.is_empty()):
    return _error("invalid_argument", "obstacles must map configured obstacle IDs to poses")
  var layout := {}
  if _obstacles != null:
    var placement: Dictionary = _obstacles.place(request["seed"], states, explicit)
    if placement.has("error"):
      return _error("invalid_argument", placement["error"])
    layout = placement["layout"]
    _collision.set_episode(doors, _obstacles, layout)
  var velocities := PackedFloat64Array()
  velocities.resize(2 * _ids.size())
  var pedestrians: RefCounted = _pedestrians.fork()
  if _obstacles != null:
    pedestrians.set_obstacles(_obstacles, layout)
  pedestrians.reset_doors(doors)
  if not pedestrians.reset(request["seed"], states):
    return _error("invalid_argument", pedestrians.error())
  return _commit("reset", request["seed"], 0, states, velocities, _all_active(), _all_active(), [], pedestrians, doors, layout)

func _step_world(request: Dictionary) -> Dictionary:
  var problem := _fields(request, ["step", "actions"], ["doors"])
  if not problem.is_empty():
    return _error("invalid_argument", problem)
  if _seed < 0:
    return _error("invalid_state", "Reset the World before stepping")
  if typeof(request["step"]) != TYPE_INT or request["step"] != _step:
    return _error("step_mismatch", "The World is at step %d" % _step)
  if not 1 in _active:
    return _error("invalid_state", "Every robot has terminated; reset the World")
  var commands = _per_robot(request["actions"], 2, _active)
  if commands is String:
    return _error("invalid_argument", "actions: " + commands)
  var doors: RefCounted = _doors.fork()
  problem = _door_commands(doors, request, false)
  if not problem.is_empty():
    return _error("invalid_argument", problem)
  var states := _states
  var velocities := _velocities
  var active := _active
  var events := []
  var pedestrians: RefCounted = _pedestrians.fork()
  for substep in range(_substeps):
    var legs: PackedFloat64Array = pedestrians.advance(states, active, _physics_dt)
    var motion := Kinematics.advance(states, velocities, commands, _physics_dt, _spec)
    if motion.is_empty():
      return _error("internal", "Kinematics rejected the step")
    var result: Dictionary = _collision.sweep(states, motion["states"], motion["velocities"], active, _physics_dt, legs)
    if result.is_empty():
      return _error("internal", "Collision checking rejected the step")
    states = result["states"]
    velocities = result["velocities"]
    active = result["active"]
    for contact in result["contacts"]:
      events.append({"type": "collision", "robot": _ids[contact["robot"]], "with": contact["with"],
        "other": _other(contact), "time": _step * _control_period() + substep * _physics_dt + contact["time"]})
    if pedestrians.advance_doors(doors, states, active, _physics_dt):
      _collision.set_doors(doors)
  return _commit("step", _seed, _step + 1, states, velocities, _active, active, events, pedestrians, doors, _obstacle_layout)

func _door_commands(doors: RefCounted, request: Dictionary, reset: bool) -> String:
  var values = request.get("doors", {})
  if not values is Dictionary:
    return "doors must be a map of door IDs to commands"
  return doors.command(values, reset)

## Scans the candidate state and adopts it only when the observation is complete. `reported`
## marks the robots that were active when the request began; only they appear in the reply.
func _commit(type: String, episode_seed: int, step: int, states: PackedFloat64Array,
    velocities: PackedFloat64Array, reported: PackedByteArray, active: PackedByteArray, events: Array,
    pedestrians: RefCounted, doors: RefCounted, layout: Dictionary) -> Dictionary:
  var door_state: Dictionary = doors.observation()
  var snapshot := {"ids": _ids, "poses": states, "robot_spec": _spec,
    "pedestrian_legs": pedestrians.legs(), "doors": door_state}
  if _obstacles != null:
    snapshot["obstacles"] = layout
  var scans: Array[Dictionary] = _lidar.scan_batch(snapshot)
  if scans.size() != _ids.size():
    return _error("internal", "Lidar did not return one scan per robot")
  _seed = episode_seed
  _step = step
  _states = states
  _velocities = velocities
  _active = active
  _pedestrians = pedestrians
  var robots := {}
  for index in range(_ids.size()):
    if not reported[index]:
      continue
    var scan := scans[index]
    robots[_ids[index]] = {
      "pose": [states[3 * index], states[3 * index + 1], states[3 * index + 2]],
      "velocity": [velocities[2 * index], velocities[2 * index + 1]],
      "terminated": active[index] == 0,
      "scan": {"angle_min": scan["angle_min"], "angle_max": scan["angle_max"],
        "angle_increment": scan["angle_increment"], "range_min": scan["range_min"],
        "range_max": scan["range_max"], "ranges": scan["ranges"].to_byte_array()},
    }
  var reply := _reply(type)
  reply["seed"] = _seed
  reply["step"] = _step
  reply["time"] = _step * _control_period()
  reply["robots"] = robots
  reply["events"] = events
  _doors = doors
  _obstacle_layout = layout
  reply["doors"] = door_state
  if _observe_pedestrians:
    reply["pedestrians"] = pedestrians.observation()
  if type == "reset" and _obstacles != null and _obstacles.observe():
    reply["obstacles"] = layout
  return reply

## Returns a float64 buffer in configured robot order, or an error message. Values are required
## exactly for the robots flagged in `expected`; the others are filled with zeros.
func _per_robot(values: Variant, width: int, expected: PackedByteArray) -> Variant:
  var ids := []
  for index in range(_ids.size()):
    if expected[index]:
      ids.append(_ids[index])
  if not values is Dictionary or values.size() != ids.size():
    return "expected exactly one entry for each of %s" % [ids]
  var result := PackedFloat64Array()
  for index in range(_ids.size()):
    if not expected[index]:
      for component in range(width):
        result.append(0.0)
      continue
    var id := _ids[index]
    var value = values.get(id)
    if not value is Array or value.size() != width:
      return "%s must be an array of %d numbers" % [id, width]
    for number in value:
      if not _finite_number(number):
        return "%s must contain finite numbers" % id
      result.append(float(number))
  return result

func _all_active() -> PackedByteArray:
  var active := PackedByteArray()
  active.resize(_ids.size())
  active.fill(1)
  return active

func _other(contact: Dictionary) -> String:
  if contact["with"] == "robot":
    return _ids[contact["other"]]
  return contact["other"]

func _fields(request: Dictionary, required: Array, optional: Array = []) -> String:
  var allowed := required + optional + ["protocol", "type"]
  for key in request:
    if not key in allowed:
      return "Unknown field: %s" % [key]
  for key in required:
    if not request.has(key):
      return "Missing field: %s" % key
  return ""

func _finite_number(value: Variant) -> bool:
  return typeof(value) == TYPE_INT or (typeof(value) == TYPE_FLOAT and is_finite(value))

func _control_period() -> float:
  return _physics_dt * _substeps

func _reply(type: String) -> Dictionary:
  return {"protocol": PROTOCOL_VERSION, "type": type}

func _error(code: String, message: String) -> Dictionary:
  var reply := _reply("error")
  reply["code"] = code
  reply["message"] = message
  return reply
