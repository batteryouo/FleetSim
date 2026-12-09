# Environment API

Status: design settled, implementation in progress (see Implementation phases).
The current client is the Python package `env/` described in `docs/protocol.md`.
The API is versioned 0.x until a consumer project depends on it; see Versioning.

FleetSim exposes a simulation environment, not a task model. The API lets a
caller configure a scene, start episodes, command robots, advance time, and
read what happened. Navigation, dispatch, reinforcement learning and any other
task logic are consumers of this API and live in separate projects.

## Layers

```text
consumer projects    navigation, dispatch, RL training, evaluation tools
                     ─────────────────────────────────────────────────────
bindings             Python (numpy views)    C++ (header-only RAII)
stable boundary      C ABI  (fleetsim.h, libfleetsim)
client core          C++17: protocol codec, transport, process launcher,
                     sensor noise, recording, map queries
wire protocol        World protocol (docs/protocol.md), MessagePack over ZeroMQ
World                Godot headless server: kinematics, collisions, lidar,
                     pedestrians, doors, obstacles
```

- The C ABI is the only boundary with a compatibility promise. The C++ and
  Python bindings are thin layers over it and ship with the library.
- The client core is implemented once. Sensor noise and recording must give
  bit-identical results for every binding, so they cannot be reimplemented per
  language.
- The wire protocol stays an internal contract between the client core and the
  World. It may still be used directly, but without the client core's noise and
  recording.

## Scope

The core API covers:

| Area | Contents |
|---|---|
| Lifecycle | Launch a local World or connect to an endpoint; configure; reset; close |
| Actions | One `(v, w)` command per robot per control period; entity commands such as door commands |
| Time | Caller-driven lockstep `step`; no wall clock |
| Observations | Ground-truth pose, velocity, scan, termination; optional sensed scan and odometry; collision events; door states; optional pedestrian and obstacle ground truth |
| Map queries | Compiled map metadata, primitives and annotations (points, doors, zones) |
| Noise | Client-side lidar and odometry noise from a noise spec (`docs/noise.md`) |
| Recording | Episode recording, marks, incident index and loading (`docs/recording.md`) |

The core API does not contain:

- Path planning, goal following, recovery behaviour or any other controller.
- Tasks, rooms as resources, locks, queues, permissions or priorities.
- Rewards, termination rules other than collisions, or training loops.
- Site data. Maps, robot specs and noise specs are inputs passed by path or
  content; private maps stay outside this repository.

Adapters such as a Gymnasium environment may be added to a binding later. They
must be built only from core API calls and must not add World behaviour.

## Concepts

- **World**: one simulation, served by one World process. A handle owns either
  a launched process or a connection to an existing endpoint.
- **Configuration**: map, one robot spec, ordered robot IDs, physics step,
  control period, and optional pedestrians, obstacles and noise. A successful
  configure ends any episode.
- **Episode**: starts at `reset(seed, poses, ...)` and advances only through
  `step`. Step index and time start at 0.
- **Robot order**: the configured order. Every array indexed by robot uses it.
- **Active robot**: a robot that has not collided in the current episode. A
  terminated robot stays in the World as an obstacle.
- **Ground truth and sensed values**: replies carry ground truth. With a noise
  spec, the client core adds sensed scan and odometry. Policies should read
  sensed values; rewards and evaluation should read ground truth.

All values use SI units and REP-103 frames, as in the protocol.

## Extension model

New World features must not require new entry points for the core loop. Each
feature is classified by who decides what happens:

- **World behaviour** is decided inside the World, for example doors that close
  on a timer, scripted pedestrians, or an elevator's own scheduling. It is
  enabled and parameterized through new keys in the configuration JSON. The C
  ABI does not change.
- **Caller control** is decided by the consumer, for example opening a given
  door or calling an elevator. It is expressed as an `fsim_command` with a new
  target kind and command values. The `fsim_world_step` signature does not
  change.
- **Entity state** that the caller must see, for example door states or an
  elevator's floor, is read through accessors on the observation. A new entity
  kind adds accessor functions, which is a minor version change.
- **Scene changes** between episodes use `configure`. Changes during an episode
  are commands or World behaviour, as above.

A feature may use more than one of these, for example an elevator that runs its
own schedule but also accepts calls. Features that need protocol support are
added to the wire protocol first and then exposed here.

## Lifecycle

```text
launch / connect ──► configure ──► reset ──► step ... step ──► close
                        ▲            ▲  │
                        │            └──┘  reset starts a new episode
                        └──────────────── configure replaces the scene
```

A rejected call leaves the configuration, episode and step index unchanged.
This mirrors the protocol guarantee and is required for every binding.

## C ABI

Header `fleetsim.h`, library `fleetsim.dll` / `libfleetsim.so`. All symbols use
the `fsim_` prefix. C99 is enough to include the header.

### Conventions

- **Handles** are opaque pointers: `fsim_world`, `fsim_observation`, `fsim_map`,
  `fsim_recorder`. Each has one `*_free` function. Freeing `NULL` is a no-op.
- **Status**: every fallible function returns `fsim_status`. `FSIM_OK` is 0.
  Protocol error codes map to their own values (`FSIM_INVALID_ARGUMENT`,
  `FSIM_INVALID_STATE`, `FSIM_STEP_MISMATCH`, `FSIM_UNSUPPORTED`, `FSIM_INTERNAL`,
  `FSIM_PROTOCOL_VERSION`, `FSIM_MALFORMED`). Client-side failures add
  `FSIM_IO`, `FSIM_TIMEOUT`, `FSIM_PROCESS` and `FSIM_NULL_ARGUMENT`.
- **Error text**: `fsim_world_last_error(world)` returns a UTF-8 message for the
  last failed call on that handle. The pointer stays valid until the next call
  on the handle.
- **Strings** are UTF-8 and null-terminated. Returned strings are owned by the
  handle that returned them.
- **Threads**: a handle is not thread-safe. Different `fsim_world` handles are
  independent and may be used from different threads or processes. There is no
  batched handle that steps several Worlds in one call; parallel training runs
  one `fsim_world` per thread or process.
- **Extensible structs** start with `uint32_t struct_size`. The caller sets it
  to `sizeof` the struct it was compiled against, so later versions can append
  fields without breaking older callers.

### Configuration input

Configuration is passed as UTF-8 JSON text, not as C structs:

```c
fsim_status fsim_world_configure(fsim_world* world, const char* config_json, size_t length);
```

The JSON object holds `map`, `robot_spec`, `robots`, and optional
`physics_dt`, `physics_steps_per_control`, `pedestrians`, `obstacles` and
`noise`, with the meanings in `docs/protocol.md` and `docs/noise.md`. Helpers
build it from files:

```c
fsim_status fsim_config_from_files(const char* map_path, const char* robot_spec_path,
                                 const char* noise_path, char** config_json_out);
void fsim_string_free(char* text);
```

Reason: the configuration is large, nested and changes with the protocol.
Mirroring it in C structs would duplicate the schema in every version. Configure
runs once per scene, so parsing cost does not matter. JSON is the only accepted
form; a MessagePack form may be added later as a minor version if a consumer
needs it.

### Stepping

Actions and resets use flat arrays in configured robot order:

```c
typedef struct {
  uint32_t struct_size;
  int32_t target_kind;            /* FSIM_TARGET_DOOR; more kinds in later versions */
  const char* target_id;          /* entity ID, for example a door annotation ID */
  int32_t command;                /* per kind, for example FSIM_DOOR_OPEN / FSIM_DOOR_CLOSE */
  const char* params_json;        /* NULL when the command has no parameters */
} fsim_command;

fsim_status fsim_world_reset(fsim_world* world, uint64_t seed,
                           const double* poses, size_t robot_count,         /* robot_count * 3: x, y, yaw */
                           const fsim_reset_options* options,                /* NULL: defaults */
                           fsim_observation** observation_out);
fsim_status fsim_world_step(fsim_world* world,
                          const double* actions, size_t robot_count,        /* robot_count * 2: v, w */
                          const fsim_command* commands, size_t command_count,
                          fsim_observation** observation_out);
```

- `actions` always covers every configured robot. Entries of terminated robots
  are ignored, so fixed-size policy outputs need no reshaping.
- `commands` apply at the start of the step, in array order. An unknown target
  kind, target ID or command rejects the whole call, and so does more than one
  command for the same target. The only target kind in 0.1 is doors, matching
  the protocol's `doors` step field.
- The client core supplies the step index, so `FSIM_STEP_MISMATCH` only occurs
  with a raw request.
- `fsim_reset_options` holds initial door states and explicit obstacle poses.
- Passing an existing observation in `*observation_out` reuses its buffers.
  Passing `NULL` allocates a new one. Reuse avoids an allocation per step in
  training loops.

### Observations

An observation handle owns all of its arrays. Accessors return views that stay
valid until the handle is freed or reused.

```c
typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t active;                 /* 0 after termination; then pose is the contact pose */
  int32_t terminated_this_step;
  double pose[3];                 /* ground truth */
  double velocity[2];
  fsim_scan scan;                  /* angles, limits, const double* ranges, size_t count */
  int32_t has_sensed;
  fsim_scan sensed_scan;
  double sensed_pose[3];
  double sensed_velocity[2];
} fsim_robot_view;

uint64_t fsim_observation_step(const fsim_observation* observation);
double   fsim_observation_time(const fsim_observation* observation);
size_t   fsim_observation_robot_count(const fsim_observation* observation);
fsim_status fsim_observation_robot(const fsim_observation* observation, size_t index, fsim_robot_view* view);
size_t   fsim_observation_event_count(const fsim_observation* observation);
fsim_status fsim_observation_event(const fsim_observation* observation, size_t index, fsim_event_view* view);
size_t   fsim_observation_door_count(const fsim_observation* observation);
fsim_status fsim_observation_door(const fsim_observation* observation, size_t index, fsim_door_view* view);
/* Pedestrian ground truth as contiguous arrays; count is 0 when not observed. */
size_t   fsim_observation_pedestrians(const fsim_observation* observation,
                                     const double** poses,       /* count * 3 */
                                     const double** velocities,  /* count * 2 */
                                     const double** legs);       /* count * 4 */
size_t   fsim_observation_obstacles(const fsim_observation* observation, fsim_obstacle_view* views, size_t capacity);
```

- Robot entries always cover every configured robot, in configured order, so
  indices are stable during an episode. This differs from the wire reply, which
  omits robots terminated before the request.
- Contiguous arrays let Python and C++ wrap the data without copying.

### Map queries

```c
fsim_status fsim_map_load(const char* path, fsim_map** map_out);
fsim_status fsim_world_map(const fsim_world* world, const fsim_map** map_out);   /* configured map */
size_t     fsim_map_annotation_count(const fsim_map* map, int32_t kind);       /* FSIM_POINT / FSIM_DOOR / FSIM_ZONE */
fsim_status fsim_map_annotation(const fsim_map* map, int32_t kind, size_t index, fsim_annotation_view* view);
fsim_status fsim_map_find(const fsim_map* map, const char* id, fsim_annotation_view* view);
size_t     fsim_map_primitives(const fsim_map* map, const fsim_box_view** boxes);
```

Map queries read the compiled map on the client side and need no protocol
change. They report geometry and labels only. Meaning such as "pickup point" or
"room" belongs to consumers.

### Recording

```c
fsim_status fsim_recorder_open(const char* directory, const fsim_recorder_options* options, fsim_recorder** out);
fsim_status fsim_world_attach_recorder(fsim_world* world, fsim_recorder* recorder);   /* before configure */
fsim_status fsim_recorder_mark(fsim_recorder* recorder, const char* label,
                               const char* robot_id,      /* NULL: no robot */
                               const char* data_json);    /* NULL: empty object */
```

- `fsim_recorder_options` holds `keep` (all episodes, or only episodes with
  incidents) and `include_scans`, as in `docs/recording.md`.
- The file layout and incident index follow `docs/recording.md`. Episodes
  written by any binding load in the existing replay viewer, and a repeated run
  writes byte-identical files.
- Reading recordings stays in the Python client and the viewer for now; a C
  reader may be added in a later minor version.

### Versioning

- `fsim_api_version()` returns `major * 10000 + minor * 100 + patch`. The header
  defines `FSIM_API_VERSION` with the same encoding.
- While the major version is 0, any release may change or remove declarations.
  Callers rebuild against the matching header. Version 1.0 is declared once a
  consumer project in another repository runs on the API.
- From 1.0, a major version may remove or change functions and struct fields. A minor
  version may add functions, enum values and trailing struct fields. A patch
  version changes no declarations.
- The protocol version, the recording format version and the map, robot and
  noise spec versions remain independent. `fsim_protocol_version()` reports the
  wire version the library speaks.

## C++ binding

Header-only `fleetsim/fleetsim.hpp` over the C ABI:

```cpp
auto world = fleetsim::World::launch();                       // or World::connect(endpoint)
world.configure(fleetsim::Config::from_files(map, spec, noise).robots({"r0", "r1"}));
auto observation = world.reset(7, {{1, 0, 0}, {2, 4, 1.5}});
std::vector<fleetsim::Action> actions{{0.5, 0.1}, {0.3, -0.2}};
observation = world.step(actions);
std::span<const double> ranges = observation.robot(0).scan().ranges();
```

- Handles are RAII and move-only.
- Errors throw `fleetsim::Error` carrying the `fsim_status` code and message.
- Views use `std::span` and `std::string_view`. They borrow from the
  observation and must not outlive it.

## Python binding

Package `fleetsim`, a wheel that bundles the library but not the World (see
Packaging). The surface follows
today's `env.World` so existing callers can move with small changes:

```python
import fleetsim

with fleetsim.World.launch() as world:
  world.configure(fleetsim.Config.from_files(map_path, spec_path, noise_path), robots=["r0", "r1"])
  observation = world.reset(seed=7, poses=[(1, 0, 0), (2, 4, 1.5)])
  observation = world.step([(0.5, 0.1), (0.3, -0.2)])
  ranges = observation.robots[0].scan.ranges   # read-only numpy view
```

- Arrays are read-only numpy views over the observation's buffers. A reused
  observation invalidates earlier views; `copy()` detaches them.
- Error statuses raise `fleetsim.Error` with a `code` attribute.
- Lookup by robot ID (`observation.robot("r0")`) is kept beside index access.

During migration, `env/` remains the reference for requests, ground truth and
recording files. Parity tests run the same configuration, seed and actions
through `env.World` and `fleetsim.World` and require identical requests, ground
truth and recording files, and sensed values within the tolerance in
Determinism.

## Determinism

With the same build, machine, configuration, seed, initial poses and actions,
every binding returns bit-identical ground truth, sensed values and recordings,
because all bindings share the client core. Cross-platform bit identity is not
promised, as in the protocol.

The client core is the reference for sensed values. The Python client `env/`
computes noise with NumPy and the Python math library, whose last-bit rounding
differs from the core's math library. Its sensed values therefore match the core
only to a tolerance of `1e-12`, relative, or absolute near zero. Where a
rounding step amplifies the last bit, larger differences are possible: a range
quantized by the lidar `resolution` may differ by one step when the unquantized
value lies at a rounding midpoint, and a range at the scan limits may become
infinite on one side only. Recording files store ground truth and no sensed values,
so they stay byte-identical. Sensed values recomputed through the core from a
recording made with `env/` may differ from those `env/` returned in the same
way.

## Packaging

- The World runs from `sim/` with a Godot 4.7.1 console binary. The library finds
  it through an explicit path in `fsim_launch_options`, then `GODOT_BIN`, then
  `PATH`, like `env.world.find_godot`.
- The Godot binary and the `sim/` project are located at run time and are not
  bundled in the library package or the Python wheel. The `sim/` path comes from
  `fsim_launch_options`, then `FLEETSIM_SIM_DIR`, then the source checkout the
  library was built from.
- CMake builds `libfleetsim` and installs a config package (`find_package(fleetsim)`).
  The client core depends on a MessagePack and a ZeroMQ library that are pinned
  like godot-cpp.
- Supported platforms are those in `docs/native-build.md`: Windows x86_64 and
  Linux x86_64.

## Consumers

- Task-level projects such as dispatch live in their own repositories and depend
  on a binding.
- A navigation controller can be a separate project or an example. It must use
  only the public API, so it also serves as an API test.
- Consumers own their scene semantics: which annotations are pickup points,
  which zones are rooms, and how rooms are reserved.

## Open scope

These features are expected but not designed. Each will follow the extension
model; none is part of 0.1.

| Feature | Open points | Likely mechanism |
|---|---|---|
| Door authority | Which agents may operate doors: robots through the caller, World rules, pedestrians or room occupants | Commands for the caller; configuration for World rules |
| Pedestrian control | Scripted only, or whether a caller may take over individual pedestrians | Configuration; commands for takeover |
| Room occupants | People inside rooms who open doors or come out, as World behaviour | Configuration |
| Elevators | Multi-floor maps, cabin state, calls, boarding | Configuration, commands, new observation accessors; protocol and map format changes first |
| Changes during an episode | Blocked corridors, moved obstacles, closed areas | Commands or World behaviour |
| Other events | Alarms or schedules that alter the scene | World behaviour; events in the observation |

## Implementation phases

| Phase | Content | Acceptance | Status |
|---|---|---|---|
| 1 | C++ client core in `client/`: codec, transport, launcher, configure/reset/step/close | Same ground truth as `env.World` for the same inputs | Done |
| 2 | Noise and recording in the client core | Bit-identical sensed values and recording files; the replay viewer loads them | |
| 3 | C ABI and C++ header | A C program runs an episode | |
| 4 | Python binding | Parity tests against `env.World` pass | |
| 5 | Map queries | Points, doors and zones of the synthetic map are listed | |

The client core build and parity tests are described in `docs/native-build.md`.
