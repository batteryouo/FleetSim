extends RefCounted
## Swept robot collision checks against body-height map geometry and other robots.
##
## `contacts(states)` lists current contacts; `sweep(...)` advances one physics step and stops
## robots at their first contact, also reporting `evaluations`, the number of separation checks. Contacts are `{robot, with, other, time}`, where `with` is "map"
## (primitive id), "door" (door id), "robot" (robot index), "pedestrian", or "obstacle".

const EXTENSION_PATH := "res://native/cadence.gdextension"
var _implementation: RefCounted

func configure(compiled_map: Dictionary, robot_spec: Dictionary) -> Error:
  _implementation = null
  if not ClassDB.class_exists("CadenceCollision"):
    var status := GDExtensionManager.load_extension(EXTENSION_PATH)
    if status != GDExtensionManager.LOAD_STATUS_OK and status != GDExtensionManager.LOAD_STATUS_ALREADY_LOADED:
      push_error("Cannot load Cadence native collision. Build the extension with CMake; see README.md")
      return ERR_UNAVAILABLE
  if not ClassDB.class_exists("CadenceCollision"):
    push_error("The loaded extension did not register CadenceCollision. Rebuild the extension with CMake")
    return ERR_UNAVAILABLE
  var implementation: RefCounted = ClassDB.instantiate("CadenceCollision")
  var status: int = implementation.call("configure", compiled_map, robot_spec)
  if status == OK:
    _implementation = implementation
  return status

func set_doors(doors: RefCounted) -> void:
  _implementation.call("set_doors", doors)

func set_episode(doors: RefCounted, obstacles: RefCounted, layout: Dictionary) -> void:
  _implementation.call("set_episode", doors, obstacles, layout)

func contacts(states: PackedFloat64Array) -> Array:
  return _implementation.call("contacts", states)

func sweep(states: PackedFloat64Array, end_states: PackedFloat64Array, velocities: PackedFloat64Array,
    active: PackedByteArray, dt: float, legs := PackedFloat64Array()) -> Dictionary:
  return _implementation.call("sweep", states, end_states, velocities, active, dt, legs)
