# World protocol v5

The World (Godot) and its clients (Python) exchange MessagePack maps over a
ZeroMQ request-reply connection. The World logic in `sim/world/runtime.gd` sees
only decoded dictionaries; `sim/transport/` owns sockets and encoding. Moving a
client to another process or machine changes the endpoint, not the World.

## Transport

- ZeroMQ ZMTP 3 over TCP with the NULL mechanism (no authentication or
  encryption; participants are trusted). The World implements the protocol in
  GDScript (`sim/transport/zmtp.gd`) and accepts one REQ or DEALER peer. A
  DEALER peer must send the empty delimiter frame that REQ adds.
- `sim/transport/server.gd` binds `127.0.0.1` on a free port by default, writes
  `tcp://ADDRESS:PORT` to `--endpoint-file`, and serves one connection. It exits
  0 after `close`, and 1 if the connection drops or no client connects within
  `--accept-timeout` seconds. `--bind` and `--port` select another interface.
- Each request is answered by exactly one reply before the next request.
  This strict alternation is the lockstep: the World advances only inside a
  `step` request.

## Encoding

- Every message is one MessagePack map with string keys. Requests and replies
  carry `protocol` (integer, `5`) and `type` (string).
- Floats are float64. Integers are signed 64-bit; larger values are malformed.
- `ranges` is MessagePack bin: little-endian float64 values, one per beam.
  `+inf` and `-inf` keep their REP-117 meanings.
- Unknown request fields are rejected. Adding, removing, or reinterpreting a
  field requires a new protocol version; the World rejects other versions with
  `protocol_version`.
- All values use REP-103 frames and SI units.

## Requests

| type | Fields | Reply |
| --- | --- | --- |
| `configure` | `map`, `robot_specs`, `robots`, `physics_dt`, `physics_steps_per_control`, optional `pedestrians` and `obstacles` | `robots`, `physics_dt`, `physics_steps_per_control`, `control_period` |
| `reset` | `seed`, `poses`, optional `doors` and `obstacles` | observation |
| `step` | `step`, `actions`, optional `doors` | observation |
| `close` | none | none; the World then exits |

`configure` fields:

- `map`: a compiled version 2 or legacy version 1 REP-103 map.
- `robot_specs`: spec name to compiled version 1 robot spec.
- `robots`: ordered array of `{id, spec}`. IDs are unique identifiers matching
  `^[A-Za-z][A-Za-z0-9_]*$`. Every robot must use the same spec
  (`unsupported` otherwise).
- `physics_dt`: positive kinematics step in seconds.
- `physics_steps_per_control`: positive integer. One control period is
  `physics_dt * physics_steps_per_control`. The Python client defaults to 0.01 s
  and 10, a 10 Hz control rate.
- `pedestrians`: optional map, omitted to disable pedestrians. `count` is required
  (integer, 0 to 10000). Optional `goals` is a nonempty list of unique point/door
  annotation IDs; the default is every point annotation in compiled order.
  Optional `spawn_regions` is a list of unique zone IDs; an empty or omitted
  list spawns at goal nav_points. `avoid_robots` and `observe` are booleans,
  both false by default. Unknown pedestrian fields are rejected.
- `obstacles`: optional map containing `catalog`, `placements`, and optional
  `observe` (boolean, default false). `catalog` maps type names, using the robot
  identifier syntax, to {parts, lidar_transparent}. Parts follow the
  [catalog part contract](map-spec.md#obstacles-and-catalog). `placements` is an
  ordered list of {type, count, regions} entries. Type must exist in the catalog,
  count is a nonnegative integer, and regions is a nonempty list of unique zone
  IDs. The total count may not exceed 1000. Instances are ordered by placement,
  with zero-based IDs numbered per type, for example `work_cart_0`. Unknown fields
  are rejected. Omission or a total count of zero disables obstacles.

When lidar cannot register all shapes or the body count exceeds Jolt's
configured limit, `configure` returns
`invalid_argument` with a diagnostic. The previous configuration and episode
remain usable. Each configured obstacle reserves one compound body.

A successful `configure` replaces any previous configuration and ends the
current episode. `reset` requires a configuration; `step` requires an episode.

`reset` fields: `seed`, an integer in `[0, 2^63 - 1]`, and `poses`, a map from
every configured robot ID to `[x, y, yaw]`. Poses in contact with blocking map
geometry or another robot are rejected with `invalid_argument` (see
[Collisions](#collisions)). Velocities start at zero, the step counter at 0, and
every robot is active. Pedestrian spawns, speeds, goals, and pauses derive from
the seed and pedestrian ID. Failed spawn sampling returns `invalid_argument`
without changing the previous episode or its random counters.

After checking robot poses, the World places obstacles and then spawns
pedestrians. `reset` accepts `obstacles`, a map from configured obstacle IDs to
explicit finite REP-103 poses `[x, y, yaw]`. Explicit poses are placed first and
may be outside their sampling zones. They obey the same clearance rules as
sampled poses. Unknown IDs and invalid poses return `invalid_argument`.

Other obstacles are sampled in configured order. Each ID has its own SplitMix64
stream derived from the seed XOR the FNV-1a hash of its ID. Each attempt selects a
region uniformly, then a uniform position inside the rotated region and a
uniform yaw in [-pi, pi). The limit is 4096 attempts per obstacle. A failed
placement rejects the reset atomically. Independent streams preserve poses when
other obstacles do not change which attempts are accepted.

Parts must clear map boxes and the robot footprint wherever their closed height
intervals meet. Each obstacle also has a bounding rectangle aligned with its
local axes and enclosing every part. This rectangle must clear other obstacle
rectangles, conservative bounds of door leaf sweeps, all door thresholds
(including leafless openings), and a 0.6 m radius around every point or door
nav_point. Geometric contact uses the 1 µm tolerance. A compiled threshold has
no explicit depth, so placement uses the depth of aligned jambs when available
and at least 0.04 m otherwise. Corridors may become disconnected.

`step` fields: `step`, the World's current step index, and `actions`, a map from
every active robot ID to `[v, w]` in m/s and rad/s. Terminated robots must not
appear. Stepping after every robot has terminated is `invalid_state`. A different step index is
rejected with `step_mismatch`, so duplicated or reordered requests cannot
advance the World. Each action is held for all physics steps of the control
period and limited by the robot spec as described in `docs/robot-spec.md`.
The scan is computed once per control period, from the final poses.
The spec's `lidar.rate_hz` does not schedule scans.

## Observations

`reset` and `step` reply with:

- `seed`, `step`, and `time` (`step` control periods, in seconds).
- `robots`: map in configured order from robot ID to the observation of each
  robot that was active when the request began:
  - `pose`: `[x, y, yaw]` of the robot's reference frame (the wheel axle).
  - `velocity`: `[v, w]` applied during the last physics step; `[0, 0]` once
    the robot has terminated.
  - `terminated`: true when the robot collided during this request. It is then
    absent from later observations.
  - `scan`: `angle_min`, `angle_max`, `angle_increment`, `range_min`,
    `range_max`, and `ranges` with LaserScan semantics.
- `events`: collision events of this request in time order, then configured
  robot order. Each is `{type: "collision", robot, with, other, time}`: `with`
  is `"map"` with a compiled primitive ID in `other`, or `"robot"` with a robot
  ID, `"door"` with the owning door ID, `"pedestrian"` with a pedestrian ID, or
  `"obstacle"` with the owning episode obstacle ID. `time` is the episode time of
  contact in seconds. A contact between two active robots yields one event for each.
- `pedestrians`: included only when configured with `observe: true`. Maps IDs
  `pedestrian_0`, `pedestrian_1`, ... in numeric order to `{pose: [x, y, yaw],
  velocity: [vx, vy], legs: [[x, y], [x, y]]}`. This ground truth is optional
  debugging/training information; lidar contains legs regardless of this flag.
- `obstacles`: included only on reset when `observe` is true and the count is
  nonzero. Maps obstacle IDs in configured order to {type, pose: [x, y, yaw]}.
  The episode uses those poses for sensing and collision regardless of this flag.

Poses and scans on the wire are ground truth. Python callers can enable
[client-side sensor noise](noise.md) to obtain separate sensed observations.

## Doors and substep order

Both observations contain `doors`, a map in compiled annotation order. Each
door with motion has `{state, fraction, blocked}`. States are `closed`,
`opening`, `open`, `closing`. Fraction runs from 0 to 1. A blocked door
retains its fraction and target. The flag describes the last physics substep.
Version 1 maps and leafless openings add no entries.

`reset(seed, poses, doors={"gate": "closed"})` accepts `open` or `closed`.
Omitted IDs use the compiled default. Reset installs the poses before testing
robot contacts or sampling pedestrian spawns. Robot contact with any parked
panel rejects the reset. Sample random layouts on the Python side.

`step(actions, doors={"gate": "open"})` accepts `open` or `close`. Omission
keeps the target. Repeating a command is idempotent. A new command replaces
the target even during obstruction. Invalid values, unknown IDs and leafless
IDs return `invalid_argument` without changing the episode. Python exposes
`observation.doors[id]` as a `DoorObservation`.

1. Validate the request and set targets on a candidate state.
2. For each substep, move pedestrians using the starting robot and door poses.
   Integrate robots and sweep their arcs against stationary panels, permanent
   obstacles, robots and moving legs. Freeze robots at their first contact.
3. Advance each door by the substep duration divided by the configured full
   travel time in the selected direction. Test the entire proposed sweep
   against the resulting active offset robot discs and pedestrian bodies and
   legs. If any leaf is obstructed, hold all leaves of that door. Retry on
   the next substep. Inactive robots are excluded from this motion guard.
4. Refresh collision and pedestrian obstacles when fractions change. A sparse
   grid overlay blocks parked or moving panels and the threshold until the
   fraction reaches 1. Pedestrians replan blocked routes, use their own seeded
   goal selection if necessary, and reconsider detours when a portal opens.
   An agent already at a newly blocked threshold can leave it.
   Connected-component labels reject unreachable goal queries before A*.
   Labels change only at reset or a fully-open/not-fully-open transition.
   Static goal anchors are reused unless a door blocks their connection.
   An agent without a reachable goal idles until a topology transition.
   Existing routes remain valid after opening; a visible goal within 8 m
   can replace a detour without another A* query.
5. After all substeps, scan the final snapshot and commit the episode.
   A standalone lidar uses the same `doors` map and reads only each fraction.
   Each leaf reserves a Jolt body. Leaf ends include the 1 μm contact tolerance
   in lidar to avoid numerical cracks between flush panels.

## Collisions

The World checks collisions for every physics step. A robot's footprint disc
(`footprint.radius` around `footprint.center`) collides with a map primitive
whose closed height interval meets the robot's `body` interval, as in map
validation, and with the discs of other robots. `lidar_transparent` does not
affect collisions.

Obstacle parts follow the same closed height interval rule and swept contact
checks as map boxes. Their poses stay fixed throughout an episode. Lidar
intersects individual part boxes on the compound body, so gaps between
supports remain visible. `lidar_transparent` is metadata for obstacle types too.

Checks follow the robot's actual arc for the step, so a thin wall or another
robot or moving leg cannot be skipped at any speed or step length. Separations at or below
`1e-6` m count as contact, so reported contact poses are at most that far from
touching.

A colliding robot is terminated for the rest of the episode: it stops at its
contact pose with zero velocity and stays in the World as an obstacle that other
robots collide with and scan. Other robots continue. There is no contact
response, sliding, or rollback.

Pedestrian contact is against two leg discs of radius 0.06 m with closed height
interval [0, 0.85] m. Only the robot terminates; pedestrians continue through
the remainder of that substep. The robot then becomes an avoidance obstacle
for pedestrians on the next substep. The pedestrian's 0.25 m navigation body
does not collide with robots or appear in lidar. If a newly frozen robot
already overlaps that navigation body, the pedestrian takes a bounded separating
motion, without moving deeper into the frozen robot.

## Pedestrian motion and sensing

The portable C++17 core is World-owned and advances before robot sweeping in
each physics substep. It uses a 0.20 m inflated grid with fixed-order eight-way
A*, continuous line-of-sight route simplification, and fixed-order ORCA-style
velocity halfplanes with a two-second neighbor horizon. A swept feasibility
guard keeps bodies outside walls and other pedestrian bodies even when the
local constraints are infeasible. Each agent starts with its own wall/robot
safe fraction. Fixed-order pair checks monotonically reduce only the two
conflicting agents' fractions and recheck the resulting relative velocities.
After 32 passes, any remaining conflicting agents stop; checks propagate
through affected pairs until safe. Unrelated agents retain their motion.
At the navigation margin, tangential or separating motion is allowed; only
motion into an obstacle is stopped. General deadlock freedom and social
behavior are not guaranteed.
No NavigationServer, RVO worker, engine timing, or wall-clock value advances it.

The navigation body has radius 0.25 m and height interval [0, 1.8] m. Static
boxes meeting that closed interval block it; a 0.002 m navigation margin is
added. The reset layout overlays obstacle parts meeting [0, 1.8] m on the
navigation grid and the avoidance geometry. Spawn reachability uses the
resulting connected components. The grid includes map geometry, goals, and zones, with one
meter of padding, and is limited to 2000000 cells. Goals without a body-clear
grid connection reject configure. Unreachable candidate goals are skipped in
deterministic order; a spawn must connect to at least one goal. Spawns are
sampled up to 4096 times per ID and cannot overlap map bodies, robots, or earlier
pedestrians. Sparse fallback goal locations may not fit the requested count.

Each ID has a SplitMix64 counter stream initialized from the episode seed XOR
the FNV-1a hash of its ASCII ID; there is no shared sequential random generator.
Speed is sampled from [0.8, 1.4] m/s. A goal is reached within 0.6 m with a
body-clear line to its nav_point, allowing multiple bodies to arrive without
competing for one exact point. The pedestrian pauses for a sampled [1, 5] s,
then chooses another reachable goal. Goal selection prefers goals without a
paused pedestrian in their arrival radius, falling back to occupied goals only
if no unoccupied alternative is reachable. A walking agent that fails to reduce
its remaining route length by 0.2 m within 5 s chooses a different reachable
goal using its own RNG stream; each 0.2 m of route progress resets that timer.
Pauses do not count as stalls. If no alternative is reachable, the existing
route remains and the agent retries after another timeout. State copies include
random counters, routes, pause/stall timers, route-progress references,
velocities, and gait phase, so
rejected requests cannot consume random state. Active robots are ignored when
`avoid_robots` is false; walls, pedestrian bodies, and frozen robots are always
avoided. When enabled, robot avoidance uses their current footprint as a local
obstacle; it does not predict future robot commands or promise collision freedom
against an independently moving robot.

Leg centers are 0.10 m to either side of the heading and swing longitudinally
in anti-phase by `0.15 * sin(phase)` m. Phase advances by
`2*pi*distance_walked/1.3`, so one full gait cycle represents 1.3 m of travel.
Paused legs stand side by side. Their maximum envelope is
`sqrt(0.10^2 + 0.15^2) + 0.06 = 0.24028` m, inside the navigation body.
Within each physics substep, center, shortest yaw, phase, and swing amplitude
interpolate continuously. Conservative advancement uses the bound
`center_speed + abs(yaw_rate)*(0.10+0.15) + abs(amplitude_rate) + 0.15*abs(phase_rate)`
plus the robot disc-center speed. This includes leg reversal and stance changes,
even when the starting and ending leg centers coincide.

Lidar receives explicit `pedestrian_legs` float64 xy pairs in its snapshot.
The native kernel intersects these planar discs analytically at scan heights
in [0, 0.85] m and takes the nearest result together with Jolt map/robot hits.
It reads no World internals and retains no pedestrian proxies between snapshots.

## Errors

A rejected request returns `{protocol, type: "error", code, message}` and leaves
the configuration, episode, and step counter unchanged.

| code | Meaning |
| --- | --- |
| `malformed` | The payload is not a decodable MessagePack map. |
| `protocol_version` | `protocol` is missing or not 5. |
| `unknown_type` | `type` is not a version 4 request. |
| `invalid_argument` | A field is missing, unknown, or invalid. |
| `invalid_state` | `reset` before `configure`, `step` before `reset`, or `step` after every robot terminated. |
| `step_mismatch` | `step` differs from the World's step index. |
| `unsupported` | Valid but unsupported, such as mixed robot specs. |
| `internal` | A World component failed; the World state is unchanged. |

## Determinism

With the same configuration, seed, initial poses, and actions, a World produces
bit-identical reply bytes, across processes on the same build and machine. The
reply has no wall-clock fields. Cross-platform bit identity is not promised;
see `docs/robot-spec.md`.

## Python client

`env.World` wraps the protocol:

```python
from env import World
from env.world import load_json

with World.launch() as world:  # GODOT_BIN or godot on PATH
  world.configure(load_json("sim/generated/synthetic_ward.json"),
                  load_json("sim/generated/robots/a100.json"), ["r0", "r1"])
  observation = world.reset(seed=7, poses={"r0": (1, 0, 0), "r1": (2, 4, 1.5)})
  observation = world.step({"r0": (0.5, 0.1), "r1": (0.3, -0.2)})
  ranges = observation.robots["r0"].scan.ranges  # read-only float64 array
  actions = {robot: (0.2, 0.0) for robot in world.active_robots}
```

Pass `pedestrians={"count": 3, "spawn_regions": ["spawn"], "observe": True}`
to `World.configure` to enable a crowd. Select zones large enough for the bodies.
The typed reply exposes `observation.pedestrians` as a dictionary of
`PedestrianObservation`, or `None` when ground truth is disabled. Reset and
step never accept pedestrian controls.

Pass `obstacles={"catalog": catalog, "placements": placements, "observe": True}` to `World.configure` and optional
`obstacles={"work_cart_0": (x, y, yaw)}` to `World.reset`. `env.obstacles.load_catalog` loads the movable
entries from the YAML catalog. The typed reply exposes `observation.obstacles` as a
dictionary of `ObstacleObservation` on observed resets, or `None`.

`World.launch(recorder=EpisodeRecorder(directory))` records every episode with
an incident index without changing the replies the caller sees; see
`docs/recording.md`.

`World(transport)` accepts any object with `request(bytes) -> bytes` and
`close()`, for example `env.transport.ZmqTransport(endpoint)` connected to a
World started elsewhere. Error replies raise `env.ProtocolError` with the code.
`World.request` sends a raw protocol map; successful `configure`, `reset`, and
`step` replies still update the client's robot IDs, active robots, and step index.

## Not in version 5

Elevators, automatic triggers, pushing or moving obstacles during an episode,
door-to-door contact and World-driven
visual animation are outside this version. Permissions, ownership and queues
belong to Python. Pedestrians cannot command doors.

There is one client per World, and robots of one spec. There are no partial
robot observations, map blocks, async stepping, or World-side sensor noise. A multi-node
World will need several peers, per-node robot subsets, and static-map partitions.
Those would be a new protocol version; replies already carry no wall-clock or
process-local data.

Version 2 adds collisions to version 1: contact rejection in `reset`, actions
for active robots only, `terminated`, and collision events.
Version 3 adds optional seeded pedestrians, moving leg collision and lidar,
and opt-in pedestrian ground truth. Version 4 adds door commands, collisions and
state. Version 5 adds per-episode obstacle placement, contact, sensing, routing,
and opt-in obstacle ground truth. Protocol versions 1 through 4 are rejected.
