extends RefCounted
## World-owned seeded pedestrian simulation; all state advances in the portable native core.
var implementation: RefCounted

func configure(map: Dictionary, robot: Dictionary, options: Dictionary) -> Error:
  implementation = ClassDB.instantiate("CadencePedestrians")
  return implementation.call("configure", map, robot, options)
func fork() -> RefCounted:
  var candidate = get_script().new()
  candidate.implementation = implementation.call("fork")
  return candidate
func reset(seed: int, robots: PackedFloat64Array) -> bool:
  return implementation.call("reset", seed, robots)
func advance(robots: PackedFloat64Array, active: PackedByteArray, dt: float) -> PackedFloat64Array:
  return implementation.call("advance", robots, active, dt)
func reset_doors(doors: RefCounted) -> void:
  implementation.call("reset_doors", doors)
func set_obstacles(obstacles: RefCounted, layout: Dictionary) -> void:
  implementation.call("set_obstacles", obstacles, layout)
func advance_doors(doors: RefCounted, robots: PackedFloat64Array, active: PackedByteArray, dt: float) -> bool:
  return implementation.call("advance_doors", doors, robots, active, dt)
func legs() -> PackedFloat64Array:
  return implementation.call("legs")
func observation() -> Dictionary:
  return implementation.call("observation")
func error() -> String:
  return implementation.call("error")
