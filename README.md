# FleetSim

FleetSim is a hospital multi-robot simulator offered as a generic environment
API. A headless Godot World simulates robots, lidar, doors, pedestrians and
movable obstacles in lockstep. Task code, such as navigation or dispatch, lives
in other repositories and drives the World through a C ABI with C++ and Python
bindings.

```
task code (other repositories)
  -> Python package `fleetsim` (ctypes) or header-only C++ binding
  -> C ABI `fleetsim.h` (fsim_*), one shared library
  -> C++17 client core in client/
  -> World protocol v5: ZeroMQ + MessagePack
  -> Godot 4.7.1 World in sim/ (Jolt physics, GDExtension kinematics and lidar)
```

New to the project or starting a new working session? Read
[development status](docs/development-status.md) first. It records what exists,
the rules that review settled, how to verify a change, and what comes next.

## Documents

| Document | Contents |
| --- | --- |
| [Development status](docs/development-status.md) | Current state, settled rules, verification checklist, next steps |
| [Environment API](docs/api.md) | C ABI, C++ and Python bindings, determinism, packaging, open scope |
| [World protocol v5](docs/protocol.md) | Messages, collisions, doors, pedestrians, movable obstacles, errors |
| [Native build](docs/native-build.md) | GDExtension kernels, client library, Python wheel, Linux builds |
| [Map spec](docs/map-spec.md) | Map source and compiled format, validation |
| [Robot spec](docs/robot-spec.md) | Robot source and compiled format, kinematics, lidar |
| [Noise](docs/noise.md) | Client-side lidar and odometry noise |
| [Recording](docs/recording.md) | Episode recording, replay viewer, re-simulation |
| [Plan extraction](docs/plan-extraction.md) | Layered drafting of maps from floor plans |
| [Project brief](docs/project-brief.md), [design context](docs/design-context.md) | Original goals and design reasons |
| [Coding standards](docs/coding-standards.md) | Rules for code and documents |
| [M3 benchmark](docs/benchmark-m3.md), [native lidar](docs/benchmark-native-lidar.md) | Lidar throughput measurements |

The repository layout:

| Path | Contents |
| --- | --- |
| `sim/` | Godot World project; `sim/generated/` holds the committed compiled maps and robots |
| `native/` | GDExtension kernels: kinematics, lidar, collision, pedestrians, doors |
| `client/` | C++ core, C ABI, C++ binding and their CTest suite |
| `python/` | `fleetsim` package and its wheel build |
| `env/` | Older Python client; the parity reference, not part of the public API |
| `assets/`, `tools/`, `spec/` | Compilers, validators, viewers, benchmarks, source specs, obstacle catalog |
| `tests/` | Python test suite |

## Setup

Validated environments use standard Godot `4.7.1.stable.official.a13da4feb`
on Windows x86_64 (MinGW GCC 13.2.0) and Linux x86_64. See
[validated environments](docs/native-build.md#validated-environments) for the
exact versions. macOS is not validated. CMake 3.25 or newer and a C++17
compiler are required.

Install the Python dependencies from the repository root:

```powershell
python -m pip install -r requirements.txt
```

For source-plan extraction and the complete test suite, also install:

```powershell
python -m pip install -r requirements-extraction.txt
```

Set the Godot console executable for the current PowerShell session. On other
machines, set `GODOT_BIN` or put `godot` / `godot4` on `PATH`:

```powershell
$env:GODOT_BIN = 'C:\path\to\Godot_v4.7.1-stable_win64_console.exe'
```

### Build the World's native extension

Build it before running Godot or the tests. On Windows, put `g++` and
`mingw32-make` on `PATH`; for Linux see
[build on Arch Linux](docs/native-build.md#build-on-arch-linux).

```powershell
cmake -S native -B build/native -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native --parallel 4
```

The first configure downloads the pinned, checksum-verified godot-cpp. The
library is written to ignored `sim/native/bin/cadence_kinematics.dll`; the file
keeps the project's earlier name. Rebuild after editing native source, then
restart Godot.

### Build the client library

```powershell
cmake -S client -B build/client -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/client --parallel 4
ctest --test-dir build/client --output-on-failure
```

The build produces `fleetsim.dll` (`libfleetsim.so.0.1` on Linux), the test
drivers and the CTest suite. The first configure fetches the pinned client
dependencies. Without `GODOT_BIN`, CTest skips the World tests and still
reports them as passed. See [C library](docs/native-build.md#c-library) for
installing the library for a CMake consumer and
[Python package](docs/native-build.md#python-package) for building the wheel.

## Quick start

Run a short episode from the checkout through the Python binding:

```powershell
$env:FLEETSIM_LIBRARY = 'build/client/fleetsim.dll'
$env:PYTHONPATH = 'python'
```

```python
import fleetsim

config = fleetsim.Config.from_files(
  "sim/generated/test_room.json", "sim/generated/robots/a100.json", None, ["r"])
with fleetsim.World.launch() as world:
  world.configure(config)
  observation = world.reset(7, [(0, 0, 0)])
  for _ in range(10):
    observation = world.step([(0.3, 0.1)])
  print(observation.step, observation.robots[0].pose)
```

Pass `spec/noise/a100.yaml` instead of `None` for sensed values with noise.
[Environment API](docs/api.md) describes observations, doors, obstacles,
recording, map queries and the C and C++ interfaces.

## Maps and robots

Compile, validate and preview a map from the repository root:

```powershell
python -m assets.build spec/maps/synthetic_ward.yaml
python -m tools.validate_map spec/maps/synthetic_ward.yaml
python -m pip install matplotlib==3.8.2
python -m tools.preview_map spec/maps/synthetic_ward.yaml --output tmp/previews/synthetic_ward.png
python -m assets.build_robot spec/robots/a100.yaml
```

Compiled maps and robots in `sim/generated/` are committed so the World runs
without Python, but they must only be regenerated through the compilers.
Shapely is used by validation only; Matplotlib is needed only for previews.
The synthetic ward exercises rows, doors, compound obstacles, annotations,
spawn zones and configuration-space validation. Movable obstacle types come
from `spec/obstacles/catalog.yaml`.

Doors are plausible, not exact. Swing doors open 90 degrees in the given
direction; sliding doors move by `slide_offset`. The compiler does not check
leaves against walls, and occasional clipping is accepted.

## Tests

Run the whole Python suite from the repository root with `GODOT_BIN` set.
Without it, the World and parity tests are skipped:

```powershell
python -m unittest discover -s tests -v
```

The binding tests load `build/client/fleetsim.dll` unless `FLEETSIM_LIBRARY` is
set, so rebuild `build/client` after any change to the library. The full
checklist for a change, including Linux, is in
[verifying a change](docs/development-status.md#verifying-a-change).

To run one area, pass its file with `-p`:

| Area | Test files |
| --- | --- |
| Map compiler and validation | `test_compiler.py`, `test_map_v1.py`, `test_map_validation.py`, `test_milestone1.py` |
| Robot compiler and kinematics | `test_robot_compiler.py`, `test_milestone2.py`, `test_native_extension.py` |
| Lidar | `test_milestone3.py`, `test_lidar_capacity.py`, `test_benchmark_m3.py` |
| Protocol and lockstep World | `test_milestone4.py` |
| Swept collisions | `test_milestone5.py` |
| Pedestrians | `test_milestone6.py`, `test_milestone81.py` |
| Doors | `test_milestone8.py`, `test_milestone84.py` |
| Movable obstacles | `test_milestone9.py` |
| Noise and recording | `test_noise.py`, `test_recording.py`, `test_replay_viewer.py` |
| Client core, bindings and map queries | `test_client_core.py`, `test_python_binding.py`, `test_map_queries.py` |
| Plan extraction and tool paths | `test_plan_extract.py`, `test_tool_paths.py` |

```powershell
python -m unittest discover -s tests -p test_milestone4.py -v
```

To run only the headless ray check against a generated map, then open the
overhead view:

```powershell
New-Item -ItemType Directory -Force tmp/logs | Out-Null
& $env:GODOT_BIN --headless --path sim --log-file (Join-Path $PWD 'tmp/logs/milestone1.log') --script res://tests/ray_distance_test.gd -- --map res://generated/test_room.json
& $env:GODOT_BIN --path sim
```

Success prints `MILESTONE_1_PASS: 13 rays` and exits with status 0.

## Benchmarks

- `python -m tools.benchmark_m3` measures lidar throughput in an exported
  release build. See [M3 benchmark](docs/benchmark-m3.md) for the export
  templates, `--smoke`, the decision rule and archived results.
- `python -m tools.benchmark_m6` measures typed Python step round trips with
  20 pedestrians, 3 stationary robots with 400 beams each, and ten 0.01 s
  physics steps per step. A repeat fails if the crowd stalls: mean speed must
  stay above 0.3 m/s and the fraction moving above 0.5, and no 10 s window may
  fall to 0.05 m/s or 0.1. It adds a wide spawn zone to an in-memory copy of the
  synthetic ward so that 20 bodies fit.
- `python -m tools.benchmark_m8` compares bare, open and cycling doors. It
  reports median and 5th/95th percentile round trips and flags median overhead
  above 20%.

Raw benchmark results stay under ignored `tmp/benchmarks/`.

## Private data

Local references, site plans, photos, previews and real-site maps belong under
ignored `tmp/`. Never copy or commit them into tracked paths.
