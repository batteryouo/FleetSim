# Development status and next steps

The entry point for a new working session. It records what exists, the rules
that past work settled, how to verify a change, and what comes next. Details
live in the linked documents; this file only points to them.

## What FleetSim is now

FleetSim is a hospital multi-robot simulator offered as a generic environment
API. Task logic, such as navigation or dispatch, lives in other repositories and
reaches the simulator only through the API.

```
task code (other repositories)
  -> Python package `fleetsim` (ctypes) or header-only C++ binding
  -> C ABI `fleetsim.h` (fsim_*), one shared library
  -> C++17 client core in client/: transport, codec, world, noise, recording, map, yaml
  -> World protocol v5: ZeroMQ + MessagePack
  -> Godot 4.7.1 World in sim/ (Jolt physics, GDExtension kinematics and lidar)
```

`env/` is the older Python client that speaks the same protocol directly. It is
the reference for parity tests and is not part of the public API.

| Path | Contents | Main documents |
|---|---|---|
| `sim/` | Godot World: robots, lidar, doors, pedestrians, movable obstacles | `protocol.md` |
| `native/` | GDExtension kernels: batched kinematics and lidar | `native-build.md`, `robot-spec.md` |
| `client/` | C++ core, C ABI, C++ binding and their tests | `api.md`, `native-build.md` |
| `python/` | `fleetsim` package and its wheel build | `api.md`, `native-build.md` |
| `env/` | Older Python client, noise and recorder | `protocol.md`, `noise.md`, `recording.md` |
| `assets/`, `tools/`, `spec/` | Compilers, validators, specs, obstacle catalog | `map-spec.md`, `plan-extraction.md` |
| `tests/` | Python suite, including parity between `env/`, the core and both bindings | — |

## Status

- World milestones: maps, robot kinematics, batched lidar, protocol, swept
  collisions, seeded pedestrians, simulated doors, movable obstacles,
  client-side sensor noise, recording and replay. All are committed.
- API phases 1 to 5 are done (see the phase table in `api.md`): client core,
  noise and recording in the core, C ABI with the C++ binding, Python binding,
  and map queries.
- Follow-ups after phase 5, all committed:
  - `fsim_launch_options.log_path` keeps the World's output in a chosen file.
  - A door's `room` may be null for doors that belong to no room.
  - `fsim_config_load_catalog` (C++ `Config::load_catalog`, Python
    `Config.load_catalog`) loads the movable entries of an obstacle catalog.
  - The C++ YAML reader resolves numbers exactly as PyYAML does.
- A single-robot trial drove an existing navigation controller through the
  Python binding on a large private floor map. It matched the `env/` path frame
  for frame, with equal recordings and step times. The trial found three gaps:
  the World log, roomless doors and the catalog loader. All three are closed.
- Size: about 21,000 tracked lines of text. The library exports 46 `fsim_`
  functions. Windows and Linux CTest each run 15 tests; the Python suite has 227.

## Settled rules

Read `api.md` for the full contract. These rules were settled by review and are
easy to break by accident:

- **Struct sizes.** Every struct starts with `struct_size`. The library accepts
  any size from the first released layout upwards. It reads a later trailing
  field only when `struct_size` covers it, and otherwise uses the field's
  default. A smaller size gives `FSIM_INVALID_ARGUMENT`. For example, launch
  options read `log_path` only when the caller's struct contains it. Test new
  trailing fields with a caller compiled against the older layout.
- **Errors.** No exception crosses the C boundary. `fsim_last_error` is
  thread-local. A closed or timed-out World gives `FSIM_IO` from every later
  call, including `fsim_world_map`.
- **Configuration** is JSON only. `fsim_config_merge` replaces top-level keys.
  A `null` value for `pedestrians`, `obstacles` or `noise` counts as absent.
  Placements of obstacles belong to the caller's scene; the library only loads
  the catalog.
- **YAML.** Noise and catalog YAML accept the subset that the map compiler reads:
  one document, YAML 1.1 scalars as PyYAML `safe_load` resolves them, string
  keys without duplicates, and anchors with aliases. Merge keys (`<<`) and
  timestamps are rejected. Every catalog number must be finite, and errors name
  the field (`entries[0].parts[0].yaw`). In YAML 1.1 a float needs a dot and a
  signed exponent, so `1e308` and `1.0e308` are strings.
- **Determinism.** Requests, ground truth and recording files are byte-exact
  between `env/` and the core. Sensed (noisy) values use the C++ core as the
  reference: MinGW `libm` and NumPy differ in the last bits, so parity for
  sensed values uses a 1e-12 tolerance.
- **Recorder failures** do not fail `step`. The recorder keeps its first error,
  which `fsim_recorder_status` reports.
- **Map handles** are immutable, may be read from several threads, and stay
  valid after the World is reconfigured or freed.
- **Versioning.** The API stays at 0.x, and callers rebuild against the matching
  header, until a consumer in another repository runs on it. Then it becomes
  1.0, and the compatibility rules in `api.md` apply.

## Verifying a change

A change is done when all of these pass. `docs/native-build.md` has the full
commands.

1. Build every Windows build directory in use. `tests/test_python_binding.py`
   loads `build/client/fleetsim.dll` unless `FLEETSIM_LIBRARY` is set, so a
   change to the library must also rebuild `build/client`. Otherwise the Python
   tests run against an old library.
2. Run CTest with `GODOT_BIN` set. Without it, the World tests are skipped, not
   failed, so the summary can still read 100% passed.
3. Run `python -m unittest discover -s tests` with `GODOT_BIN` set. Without it,
   the parity tests are skipped.
4. Run the Linux build and CTest. The Python package needs Python 3.10 or
   later, so a Linux machine with an older Python checks only the C and C++
   parts.
5. Check that the build has no warnings, that `git diff --check` passes, and
   that new lines are at most 120 characters, as `coding-standards.md` requires.
6. For an export change, check that the library's `fsim_` exports match the
   functions in `fleetsim.h`. For a wheel change, run `tests/check_wheel.py`.

## Lessons from review

- Write a test that fails without the fix. A mutation check, which reverts the
  fix and watches the test fail, caught an ABI test that would have passed
  either way.
- Behaviour that copies a reference implementation should be ported step by
  step, not patched case by case. The YAML number fixes took three review
  rounds until the integer and float readers followed PyYAML's
  `construct_yaml_int` and `construct_yaml_float` directly. A comparison script
  over edge values, run against PyYAML, settles parity faster than single cases.
- Each change that crosses the layers touches about ten files. Making door
  `room` nullable changed the source schema, the compiler, the Godot loader,
  the C++ map reader, the header, both bindings, the docs and the tests.
- JSON cannot hold non-finite numbers. Check them at load time, before
  serialisation turns them into `null`.

## Next steps

1. **First external consumer.** Build a navigation controller in a separate
   repository. It may use only the wheel-installed `fleetsim` package and the
   public documents, never `env/`, `tools/` or other files from this
   repository. Acceptance:
   - The wheel installs into a clean environment, using `tests/check_wheel.py`
     as the model.
   - The controller launches a World, configures a map with obstacles and noise,
     drives a robot to a goal with A* and DWA, and records the episode.
   - It runs on the synthetic ward in `sim/generated/`; private maps stay out of
     both repositories.
   - Every friction point becomes a finding for this repository. Candidates are
     how a consumer finds Godot, `sim/` and the generated maps, and whether the
     documents are enough to write the controller.

   Still open: whether to port the original navigation node's logic or the
   stronger demo controller, and whether the consumer references the planner
   sources or copies them.
2. **The future of `env/`.** Once the consumer runs, choose one: delete `env/`,
   make it a thin wrapper over `fleetsim`, or keep it only as the parity
   reference. Until then, every protocol change must update both clients.
3. **Declare 1.0** once step 1 passes.
4. **Open scope.** Door authority, pedestrian control, room occupants,
   elevators, changes during an episode and other events are listed in the
   Open scope table of `api.md`. None is designed yet, and each needs a decision
   before work starts.
