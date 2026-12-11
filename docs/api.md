# Environment API

Status: version 0.1; implementation phases 1 to 5 are done (see Implementation
phases). The older Python client `env/` described in `docs/protocol.md` remains
the parity reference and is not part of the API. The API is versioned 0.x until
a consumer project depends on it; see Versioning.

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
  `fsim_status_name(status)` returns a static name such as `"invalid_argument"`.
- **Error text**: `fsim_last_error()` returns a UTF-8 message for the last
  failed call on the calling thread. Every failing call sets it; successful calls
  leave it unchanged. The pointer stays valid until the next failing call on the
  same thread. Thread-local storage also covers calls without a handle, such as
  a failed launch.
- **No exceptions cross the boundary.** An unexpected internal failure returns
  `FSIM_INTERNAL`.
- **Arguments**: a required pointer that is `NULL` gives `FSIM_NULL_ARGUMENT`.
  An array length that does not match the configured robot count, an index out
  of range, or a `struct_size` smaller than the first released size gives
  `FSIM_INVALID_ARGUMENT`.
- **Plain accessors** return a value instead of `fsim_status`: the observation
  seed, step, time, counts, pedestrian arrays and pedestrian ID. With valid
  arguments they cannot fail. With a `NULL` handle or an index out of range they
  return 0, 0.0 or `NULL` and set `fsim_last_error()`. A zero from an accessor
  is therefore not an error signal; callers that need to tell the difference
  check their arguments first. `fsim_api_version`, `fsim_protocol_version`,
  `fsim_status_name` and `fsim_last_error` never fail and never set the last
  error.
- **Strings** are UTF-8 and null-terminated. Strings returned through a view are
  owned by the handle that returned them. Strings returned through `char**`
  belong to the caller and are released with `fsim_string_free`.
- **Threads**: a handle is not thread-safe. Different `fsim_world` handles are
  independent and may be used from different threads or processes. There is no
  batched handle that steps several Worlds in one call; parallel training runs
  one `fsim_world` per thread or process.
- **Extensible structs** start with `uint32_t struct_size`. For input structs,
  the caller sets it to `sizeof` the struct it was compiled against, and the
  library reads only that many bytes; missing trailing fields take their
  defaults. For view structs that the library fills, the caller sets it the same
  way, and the library writes only that many bytes. Later versions append fields
  only.

### World handles

```c
typedef struct {
  uint32_t struct_size;
  const char* godot_path;         /* NULL: GODOT_BIN, then PATH */
  const char* sim_path;           /* NULL: FLEETSIM_SIM_DIR, then the source checkout */
  const char* bind;               /* NULL: "127.0.0.1" */
  uint32_t startup_timeout_ms;    /* 0: 60000 */
  uint32_t request_timeout_ms;    /* 0: 60000 */
  uint32_t stop_timeout_ms;       /* 0: 10000 */
  const char* log_path;           /* NULL: a temporary file removed with the World handle */
} fsim_launch_options;

fsim_status fsim_world_launch(const fsim_launch_options* options, fsim_world** world_out);  /* options may be NULL */
fsim_status fsim_world_connect(const char* endpoint, uint32_t request_timeout_ms, fsim_world** world_out);
fsim_status fsim_world_close(fsim_world* world);
void        fsim_world_free(fsim_world* world);
```

- `fsim_world_close` asks the World to exit, stops a launched process and ends
  the current recorded episode. It returns the first recording failure, if any.
  Later calls on the handle return `FSIM_IO`.
- `fsim_world_free` closes the handle if needed, ignores errors and releases it.
- A launched World writes its standard output and error to `log_path`, which
  is created or truncated and kept after the handle is freed. Without it the
  output goes to a temporary file that is removed with the handle. A file that
  cannot be written makes the launch fail with `FSIM_IO`. Use the log to check
  for World-side errors that the protocol does not report.
- A request timeout closes the connection, as in the Python client. The handle
  then returns `FSIM_IO` until it is freed.

### Configuration input

Configuration is passed as UTF-8 JSON text, not as C structs:

```c
fsim_status fsim_world_configure(fsim_world* world, const char* config_json, size_t length);
```

The JSON object holds `map`, `robot_spec`, `robots`, and optional
`physics_dt`, `physics_steps_per_control`, `pedestrians`, `obstacles` and
`noise`, with the meanings in `docs/protocol.md` and `docs/noise.md`. A
`pedestrians`, `obstacles` or `noise` value of `null` counts as absent, so
`"noise": null` disables noise. Helpers build it from files and edit it without
a JSON library on the caller's side:

```c
fsim_status fsim_config_from_files(const char* map_path, const char* robot_spec_path,
                                   const char* noise_path,              /* NULL: no noise */
                                   const char* const* robot_ids, size_t robot_count,
                                   char** config_json_out);
fsim_status fsim_config_merge(const char* config_json, const char* patch_json,
                              char** config_json_out);                 /* replaces top-level keys */
fsim_status fsim_config_load_catalog(const char* catalog_path, char** catalog_json_out);
void fsim_string_free(char* text);
```

`fsim_config_merge` replaces each top-level key of the configuration with the
value from the patch, so a caller can add `pedestrians` or change `physics_dt`
with a short JSON literal.

`fsim_config_load_catalog` reads an obstacle catalog YAML such as
`spec/obstacles/catalog.yaml` and returns its movable entries as the JSON object
that `obstacles.catalog` expects, keyed by catalog ID with `parts` and
`lidar_transparent`. Static entries are skipped. It checks `version: 1`, unique
IDs, the entry kinds and that every number in the file is finite, naming the
field of the first failure; the World checks part geometry at configure.
Placements belong to the caller's scene, so the caller adds `placements` and
merges the whole `obstacles` value.

Catalog and noise YAML accept the subset the map compiler reads: one document,
YAML 1.1 scalars as PyYAML `safe_load` resolves them, string keys without
duplicates, and anchors with aliases. Merge keys (`<<`) and timestamps are
rejected. Floats that overflow become infinite and so fail the finite check;
floats that underflow become zero; integers beyond 64 bits become the nearest
double. `env.obstacles.load_catalog` uses plain `safe_load` and is more
lenient: it accepts merge keys and non-finite numbers.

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
  const char* doors_json;         /* NULL, or {"door_id": "open" | "closed", ...} */
  const char* obstacles_json;     /* NULL, or {"obstacle_id": [x, y, yaw], ...} */
} fsim_reset_options;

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
- `fsim_reset_options` holds initial door states and explicit obstacle poses, in
  the protocol's JSON shapes.
- Passing an existing observation in `*observation_out` reuses its buffers.
  Passing `NULL` allocates a new one. Reuse avoids an allocation per step in
  training loops. A failed call leaves `*observation_out` and its contents
  unchanged.

### Observations

An observation handle owns all of its arrays and strings and does not depend on
the World handle; it may outlive it. Accessors return views that stay valid
until the handle is freed or reused.

```c
typedef struct {
  double angle_min, angle_max, angle_increment, range_min, range_max;
  const double* ranges;
  size_t count;
} fsim_scan;

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t active;                 /* 0 after termination; then pose is the contact pose */
  int32_t terminated_this_step;
  double pose[3];                 /* ground truth */
  double velocity[2];
  fsim_scan scan;
  int32_t has_sensed;
  fsim_scan sensed_scan;
  double sensed_pose[3];
  double sensed_velocity[2];
} fsim_robot_view;

typedef struct {
  uint32_t struct_size;
  const char* type;               /* "collision" */
  const char* robot;
  const char* with;               /* "map", "robot", "door", "pedestrian", "obstacle" */
  const char* other;              /* ID of the primitive, robot, door, pedestrian or obstacle */
  double time;
  const char* json;               /* the whole event map as JSON, for fields added later */
} fsim_event_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t state;                  /* FSIM_DOOR_CLOSED / OPENING / OPEN / CLOSING */
  double fraction;
  int32_t blocked;
} fsim_door_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  const char* type;
  double pose[3];
} fsim_obstacle_view;

uint64_t    fsim_observation_seed(const fsim_observation* observation);
uint64_t    fsim_observation_step(const fsim_observation* observation);
double      fsim_observation_time(const fsim_observation* observation);
size_t      fsim_observation_robot_count(const fsim_observation* observation);
fsim_status fsim_observation_robot(const fsim_observation* observation, size_t index, fsim_robot_view* view);
size_t      fsim_observation_event_count(const fsim_observation* observation);
fsim_status fsim_observation_event(const fsim_observation* observation, size_t index, fsim_event_view* view);
size_t      fsim_observation_door_count(const fsim_observation* observation);
fsim_status fsim_observation_door(const fsim_observation* observation, size_t index, fsim_door_view* view);
size_t      fsim_observation_obstacle_count(const fsim_observation* observation);
fsim_status fsim_observation_obstacle(const fsim_observation* observation, size_t index, fsim_obstacle_view* view);
/* Pedestrian ground truth as contiguous arrays; count is 0 when not observed.
   Each output pointer may be NULL when not wanted; with count 0 the arrays are NULL. */
size_t      fsim_observation_pedestrians(const fsim_observation* observation,
                                         const double** poses,       /* count * 3 */
                                         const double** velocities,  /* count * 2 */
                                         const double** legs);       /* count * 4 */
const char* fsim_observation_pedestrian_id(const fsim_observation* observation, size_t index);
void        fsim_observation_free(fsim_observation* observation);
```

- Robot entries always cover every configured robot, in configured order, so
  indices are stable during an episode. This differs from the wire reply, which
  omits robots terminated before the request.
- Doors, obstacles and pedestrians keep the protocol's order. Obstacles are
  present only on the reset observation, as in the protocol.
- Every event yields a view, including kinds this version does not know. A
  string field that the event lacks, that is not a string, or that contains a
  NUL character is `NULL`, and a missing or non-numeric `time` is NaN. `json`
  always holds the whole event. Invalid UTF-8 in an event reads as U+FFFD in
  both the fields and `json`, so a field that is present equals the same field
  of `json`. Building the views cannot fail after the World has advanced.
- Contiguous arrays let Python and C++ wrap the data without copying.

### Map queries

```c
/* Annotation kinds; FSIM_ANNOTATION_ALL selects every kind in compiled order. */
#define FSIM_ANNOTATION_ALL   0
#define FSIM_ANNOTATION_POINT 1
#define FSIM_ANNOTATION_DOOR  2
#define FSIM_ANNOTATION_ZONE  3
#define FSIM_ANNOTATION_OTHER 4   /* a kind this library version does not know */

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t kind;
  const char* label;              /* points and zones; NULL otherwise */
  const char* room;               /* doors with a room; NULL otherwise */
  double center[2];               /* the point of a point; the center of a door or zone */
  double size[2];                 /* zones; 0 otherwise */
  double yaw;                     /* doors and zones; 0 otherwise */
  double width;                   /* doors; 0 otherwise */
  int32_t has_nav_point;          /* points and doors */
  double nav_point[2];
  int32_t has_motion;             /* doors with moving leaves; doors without them are always open */
  const char* json;               /* the whole annotation as JSON, including door motion */
} fsim_annotation_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  double center[2];
  double size[2];
  double yaw;
  double z_min, z_max;
  const char* kind;               /* obstacle kind for obstacle primitives; NULL for walls */
  int32_t lidar_transparent;
  const char* json;               /* the whole primitive as JSON */
} fsim_primitive_view;

fsim_status fsim_map_load(const char* path, fsim_map** map_out);          /* compiled map JSON, version 1 or 2 */
fsim_status fsim_world_map(const fsim_world* world, fsim_map** map_out);  /* map of the last successful configure */
void        fsim_map_free(fsim_map* map);
const char* fsim_map_id(const fsim_map* map);
uint32_t    fsim_map_version(const fsim_map* map);
size_t      fsim_map_annotation_count(const fsim_map* map, int32_t kind);
fsim_status fsim_map_annotation(const fsim_map* map, int32_t kind, size_t index, fsim_annotation_view* view);
fsim_status fsim_map_find(const fsim_map* map, const char* id, fsim_annotation_view* view);
size_t      fsim_map_primitive_count(const fsim_map* map);
fsim_status fsim_map_primitive(const fsim_map* map, size_t index, fsim_primitive_view* view);
fsim_status fsim_map_find_primitive(const fsim_map* map, const char* id, fsim_primitive_view* view);
```

Map queries read the compiled map on the client side and need no protocol
change. They report geometry and labels only. Meaning such as "pickup point" or
"room" belongs to consumers.

- **Format**: the compiled map contract in `docs/map-spec.md`, version 1 or 2,
  frame `rep103`, metres and radians. `fsim_map_load` checks the version, the
  frame and the fields the accessors read. It fails with `FSIM_IO` for an
  unreadable file and `FSIM_INVALID_ARGUMENT` for malformed content. A string
  that a view returns as a C string (an ID, `label`, `room` or primitive
  `kind`) must not contain a NUL character, so that it is returned whole. The
  loader does not repeat the compiler's full validation; the World still
  validates the map on configure. If a configured map fails these checks,
  `fsim_world_map` gives the same error and configure is not affected.
- **Order**: annotations and primitives keep compiled order, which is also the
  order of the `doors` observation. An index for one kind counts only that kind.
- **Unknown kinds**: an annotation of a kind this version does not know is kept
  with `FSIM_ANNOTATION_OTHER`; only `json` describes it. Unknown fields of known
  kinds appear only in `json`. Maps from newer compilers therefore still load.
- **Lookup**: `fsim_map_find` searches annotation IDs and
  `fsim_map_find_primitive` primitive IDs, such as the `other` of a collision
  with the map. An ID that is not present gives `FSIM_INVALID_ARGUMENT`.
- **Ownership**: `fsim_world_map` returns a new handle that the caller frees; it
  does not depend on the World and stays valid after a later configure or after
  the World is freed. Before the first successful configure it gives
  `FSIM_INVALID_STATE`. A map handle is immutable, so several threads may read
  the same handle at once; this is the one exception to the thread rule in
  Conventions.
- `fsim_map_id`, `fsim_map_version` and the counts are plain accessors. An
  unknown kind value gives count 0 and sets the last error.

### Recording

```c
typedef struct {
  uint32_t struct_size;
  int32_t keep;                   /* FSIM_KEEP_ALL (default) / FSIM_KEEP_INCIDENTS */
  int32_t include_scans;
} fsim_recorder_options;

fsim_status fsim_recorder_open(const char* directory, const fsim_recorder_options* options,  /* NULL: defaults */
                               fsim_recorder** recorder_out);
fsim_status fsim_world_attach_recorder(fsim_world* world, fsim_recorder* recorder);   /* before configure */
fsim_status fsim_recorder_mark(fsim_recorder* recorder, const char* label,
                               const char* robot_id,      /* NULL: no robot */
                               const char* data_json);    /* NULL: empty object */
fsim_status fsim_recorder_status(const fsim_recorder* recorder, const char** message_out);  /* message_out may be NULL */
fsim_status fsim_recorder_close(fsim_recorder* recorder);
void        fsim_recorder_free(fsim_recorder* recorder);
```

- A recorder serves one World at a time. The World holds its own reference, so
  the caller may free the recorder handle while it is attached; recording goes
  on until the World closes.
- A recording failure does not fail the World call. The reset or step returns
  `FSIM_OK` with its observation, because the World has already advanced. The
  recorder stops recording and keeps the first failure, which
  `fsim_recorder_status`, `fsim_recorder_close` and `fsim_world_close` return:
  `FSIM_IO` for a file error and `FSIM_INTERNAL` for any other.
  A mark on a failed recorder returns that failure.
- `fsim_recorder_close` ends the current episode and writes its index. Recording
  resumes at the next reset if the recorder is still attached and has not
  failed.
- The file layout and incident index follow `docs/recording.md`. Episodes
  written by any binding load in the existing replay viewer, and a repeated run
  writes byte-identical files.
- A stored configuration holds the canonical noise spec: the validated spec
  with fields in spec order and every model value as a float. `env/` stores the
  noise dict it was given, so its configuration files match the core's when
  that dict came from `env.noise.load_noise`.
- Reading recordings stays in the Python client and the viewer for now; a C
  reader may be added in a later minor version.

### Versioning

- `fsim_api_version()` returns `major * 10000 + minor * 100 + patch`. The header
  defines `FSIM_API_VERSION` with the same encoding. The first release is 0.1.0.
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

Header-only `fleetsim/fleetsim.hpp` over the C ABI. It needs C++17:

```cpp
auto world = fleetsim::World::launch();                       // or World::connect(endpoint)
world.configure(fleetsim::Config::from_files(map, spec, noise, {"r0", "r1"}));
auto observation = world.reset(7, {{1, 0, 0}, {2, 4, 1.5}});
std::vector<fleetsim::Action> actions{{0.5, 0.1}, {0.3, -0.2}};
world.step(actions, observation);                              // reuses the observation
world.step(actions, observation, {fleetsim::Command::open_door("north1_door")});
fleetsim::Span<const double> ranges = observation.robot(0).scan().ranges();
```

- Handles are RAII and move-only. `Config` holds JSON text and offers `merge`;
  `Config::load_catalog(path)` returns the catalog as JSON text.
- `fleetsim::Command` owns its target ID and parameters. `Command::open_door(id)`
  and `Command::close_door(id)` build door commands; the constructor
  `Command(target_kind, target_id, command, params_json)` covers later kinds.
  An ID or parameter text containing NUL is rejected before the library call.
- Event accessors `type()`, `robot()`, `with()` and `other()` return
  `std::optional<std::string_view>`, empty for a field the event lacks.
- Errors throw `fleetsim::Error` carrying the `fsim_status` code and message.
- `Map::load(path)` and `world.map()` return a `Map` with `id()`, `version()`,
  `annotation_count(kind)`, `annotation(kind, index)`, `find(id)`,
  `primitive_count()`, `primitive(index)` and `find_primitive(id)`. Annotation
  and primitive views borrow from the map and must not outlive it.
- `fleetsim::Span` is a minimal read-only view (`data`, `size`, iteration,
  indexing), because `std::span` needs C++20. Views and `std::string_view`
  values borrow from the observation and must not outlive it or its reuse.

## Python binding

Package `fleetsim`, a wheel that bundles the library but not the World (see
Packaging). It is pure Python over the C ABI through `ctypes`, with numpy as its
only dependency, so it needs no compiler and exercises the ABI as any other
language would. The surface stays close to today's `env.World` so existing
callers can move with small changes:

```python
import fleetsim

config = fleetsim.Config.from_files(map_path, spec_path, noise_path, ["r0", "r1"])
config.merge({"physics_dt": 0.01})
with fleetsim.World.launch() as world:
  world.configure(config)
  observation = world.reset(7, [(1, 0, 0), (2, 4, 1.5)])
  observation = world.step([(0.5, 0.1), (0.3, -0.2)], doors={"north1_door": "open"})
  ranges = observation.robots[0].scan.ranges   # read-only numpy view
  r1 = observation.robot("r1")
```

- **Library lookup**: `FLEETSIM_LIBRARY` names the shared library file if set;
  otherwise the package loads the library bundled next to it.
- **World**: `World.launch(godot=None, sim=None, bind=None, startup_timeout=60.0,
  request_timeout=60.0, stop_timeout=10.0, log=None)` and `World.connect(endpoint,
  request_timeout=60.0)` take seconds, as `env/` does; `log` is the `log_path`. `close()` is explicit or
  runs at the end of a `with` block; an exception raised in the block is never
  replaced by a close error.
- **Config**: `Config.from_files(map, spec, noise, robots)` with `noise=None` for
  no noise, `Config(dict_or_json_text)`, `merge(dict_or_json_text)` with the C ABI
  merge rule, `Config.load_catalog(path)`, which returns the catalog as a dict,
  and `text` and `to_dict()` for inspection.
- **Poses and actions**: a sequence in configured robot order, an array of shape
  `(n, 3)` or `(n, 2)`, or a dict keyed by robot ID. A reset dict covers every
  robot. A step dict may leave out terminated robots, as in `env/`.
- **Doors**: `reset(..., doors={"id": "open" | "closed"}, obstacles={"id": (x, y,
  yaw)})` and `step(..., doors={"id": "open" | "close"})`, as in `env/`.
- **Observations are never reused.** Each reset and step returns a new
  `Observation`. Arrays are read-only numpy views over its buffers, and every
  view keeps its observation alive, so a view stays valid and unchanged however
  long it is kept. Reason: Python callers store observations, for example in
  replay buffers, and a reused buffer would change them silently; a new handle
  per step costs little next to the World round trip.
- **Observation fields**: `seed`, `step`, `time`; `robots`, a tuple in configured
  order that includes terminated robots, and `robot(id)`; `events`; `doors` and
  `obstacles`, dicts keyed by ID; `pedestrians`. Each robot has `id`, `active`,
  `terminated_this_step`, `pose`, `velocity`, `scan` and `sensed` (`None`
  without noise, otherwise `scan`, `pose` and `velocity`). Each event has
  `type`, `robot`, `with_`, `other`, `time` and `data`, the whole event as a
  dict; a field the event lacks is `None` and a missing time is NaN.
  `pedestrians` has `ids`, `poses` `(n, 3)`, `velocities` `(n, 2)` and `legs`
  `(n, 2, 2)`, and is empty when pedestrians are not observed. Door states
  are the strings `"closed"`, `"opening"`, `"open"` and `"closing"`. Poses and
  velocities are tuples of floats; scan ranges are arrays.
- **Recording**: `Recorder(directory, keep="all", include_scans=False)`,
  `world.attach_recorder(recorder)` before configure, `recorder.mark(label,
  robot=None, **data)`, `recorder.error` (`None` or the first failure as a
  `fleetsim.Error`) and `recorder.close()`.
- **Maps**: `Map.load(path)` and `world.map()` return a `Map` with `id`,
  `version`, `annotations` (a tuple in compiled order), `points`, `doors` and
  `zones` (dicts keyed by ID in compiled order), `primitives`, `find(id)` and
  `find_primitive(id)`; the two finders raise `KeyError` for an unknown ID. An
  annotation has `id`, `kind` (`"point"`, `"door"`, `"zone"` or the unknown kind's
  name), `label`, `room`, `center`, `size`, `yaw`, `width`, `nav_point` (`None`
  for zones), `has_motion` and `data`, the whole annotation as a dict; fields that
  do not apply to the kind are `None`, and so is `room` for a door that belongs to
  no room. A primitive has `id`, `center`, `size`,
  `yaw`, `z_min`, `z_max`, `kind`, `lidar_transparent` and `data`. All values are
  copied, so a `Map` holds no native handle after it is built.
- **Errors**: a status other than `FSIM_OK` raises `fleetsim.Error`, a
  `RuntimeError` with `code` (the `fsim_status` value), `name` and the message
  from `fsim_last_error`. A value that Python cannot convert, such as a pose of
  the wrong length, raises `TypeError` or `ValueError` before the library is
  called.
- **Threads**: `ctypes` releases the GIL during library calls, so Worlds on
  different threads step in parallel. One World is still not thread-safe.

During migration, `env/` remains the reference for requests, ground truth and
recording files. Parity is a chain: the core matches `env.World` as in phases 1
and 2, with identical requests, ground truth and recording files and sensed
values within the tolerance in Determinism; the Python binding matches the core
exactly, because both run the same scenarios through the same library.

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
- CMake builds the shared library `fleetsim` and installs it with `fleetsim.h`,
  `fleetsim/fleetsim.hpp` and a config package (`find_package(fleetsim)`, target
  `fleetsim::fleetsim`). Third-party dependencies are pinned like godot-cpp and
  linked statically, so the library exports only `fsim_` symbols and needs no
  runtime DLLs beyond the operating system's; on MinGW this includes the GCC and
  C++ runtimes. The Linux soname carries major and minor while the major version
  is 0 (`libfleetsim.so.0.1`).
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
| 2 | Noise and recording in the client core | Recording files identical to `env/`; sensed values as in Determinism; the replay viewer loads them | Done |
| 3 | C ABI and C++ header | A C program runs an episode | Done |
| 4 | Python binding | Parity tests against `env.World` pass | Done |
| 5 | Map queries | Points, doors and zones of the synthetic map are listed | Done |

The client core build and parity tests are described in `docs/native-build.md`.
