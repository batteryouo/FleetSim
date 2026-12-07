# Cadence

Cadence is a lightweight multi-robot simulation project. Milestone 1 provides a
YAML map compiler, a minimal Godot world, and headless physics ray-distance checks.
Milestone 2 adds a robot spec compiler and batched float64 differential-drive
kinematics implemented in a C++ GDExtension. Milestone 3 stage 1 adds batched lidar
queries implemented in the C++ GDExtension using Jolt 3D, with an exported-release benchmark.
Layered source-plan tooling produces local ward drafts and PDF overlays.
Milestone 4 adds a versioned ZeroMQ/MessagePack World protocol and the Python
`env.World` lockstep client. Milestone 5 adds swept collision checks: a robot
that collides is terminated and stays as an obstacle. Noise, pedestrians, and
multi-node operation remain later work.

## Setup

Validated environments use standard Godot `4.7.1.stable.official.a13da4feb`:

| Platform | Python | CMake | Compiler | glibc |
| --- | --- | --- | --- | --- |
| Windows x86_64 | 3.11.6 | 3.28.2 | MinGW GCC 13.2.0 | Not applicable |
| Arch Linux x86_64 | 3.11.16 | 4.4.4 | GCC 16.2.1 | 2.44 |

Both environments passed the 37-test M1/M2 suite; the Arch run validated commit `6ca0d76`.
The M3 release benchmark and C++ lidar suite are validated on Windows only.
See [Linux build and validation](docs/native-build.md#build-on-arch-linux) for
the exact Linux commands and [binary portability](docs/native-build.md#linux-binary-portability)
for target ABI requirements. macOS remains unvalidated.
Install Python dependencies from the repository root in a Python environment:

```powershell
python -m pip install -r requirements.txt
```

For source-plan extraction and the complete test suite, also install:

```powershell
python -m pip install -r requirements-extraction.txt
```

The extractor's PDF and plotting packages are tooling dependencies. See
[layered plan extraction](docs/plan-extraction.md) for configuration, synthetic
tests, and commands to generate YAML, compile JSON, validate connectivity, and
render an overlay. Real-site input and output files remain under ignored `tmp/`.

Build the native extension before running Godot or the test suite. CMake 3.25 or
newer and a C++17 compiler are required. On Windows, put `g++` and `mingw32-make`
on `PATH` for this generator; use the linked Linux commands on Arch:

```powershell
cmake -S native -B build/native -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native --parallel 4
```

The first configure downloads the pinned, checksum-verified godot-cpp dependency.
The DLL is written to ignored `sim/native/bin/cadence_kinematics.dll`; native
binaries and build caches are not committed. Rebuild after editing native source,
then restart Godot. See [native build](docs/native-build.md) for dependency,
precision, and offline-build details.

Use the Godot console executable on Windows. Set its actual path for the current
PowerShell session; no persistent environment changes are required:

```powershell
$env:GODOT_BIN = 'C:\path\to\Godot_v4.7.1-stable_win64_console.exe'
```

On other machines, set `GODOT_BIN` to the local executable or put `godot` / `godot4`
on `PATH`. Tests fail if Godot is unavailable; they do not skip the acceptance test.

## Map compilation, validation and preview

Install requirements.txt, which pins Shapely 2.1.2 for validation tooling only.
The map compiler does not import Shapely. The Arch validation record must be
rerun with the expanded map suite and this new dependency.

```powershell
python -m assets.build spec/maps/synthetic_ward.yaml
python -m tools.validate_map spec/maps/synthetic_ward.yaml
python -m pip install matplotlib==3.8.2
python -m tools.preview_map spec/maps/synthetic_ward.yaml --output tmp/previews/synthetic_ward.png
```

Matplotlib is needed only for PNG previews. Missing local reference images are
reported and skipped; compile and validation do not depend on them. The synthetic
map exercises rows, subtractive doors, compound obstacles, annotation kinds,
spawn zones, and spec-derived configuration-space validation. See
[map spec](docs/map-spec.md) for defaults and the clear-width definition.

## Compile and test

Run these commands from the repository root:

```powershell
python -m assets.build spec/maps/test_room.yaml
python -m assets.build_robot spec/robots/a100.yaml
python -m unittest discover -s tests -v
```

Both compilers use module invocation (`python -m`) from the repository root.
The map compiler writes `sim/generated/test_room.json`. Generated maps are committed
so the Godot world can run without Python, but must only be regenerated through
`assets/build.py`. The test suite also compiles a fresh temporary map and loads it
into real Godot physics before checking 13 rays with a 1 mm distance tolerance.
The robot compiler writes `sim/generated/robots/a100.json`. Milestone 2 tests compile
fresh robot configurations and run headless motion checks, including the 1 m/s for
2 s acceptance case, acceleration ramps, and bit-identical batch/single execution.
Both kinematics and lidar require the C++ extension; tests check that their native classes are loaded;
there is no script fallback. Isolated loader tests cover a fresh project without
editor import caches and a missing DLL.

To run only the robot compiler and Milestone 2 tests:

```powershell
python -m unittest discover -s tests -p test_robot_compiler.py -v
python -m unittest discover -s tests -p test_milestone2.py -v
```

Milestone 3 functional checks run Jolt headless, including independent geometric
expectations within 1e-4 m on a generated stress map and repeatable snapshot scans:

```powershell
python -m unittest discover -s tests -p test_milestone3.py -v
```

For the release benchmark, build the extension with
`-DCMAKE_BUILD_TYPE=Release -DGODOTCPP_TARGET=template_release`, install matching
Godot export templates, then run:

```powershell
python -m tools.benchmark_m3
```

Alternatively pass `--release-template C:\path\to\windows_release_x86_64.exe`
(Linux: `linux_release.x86_64`) to use an extracted official release template.
The tool exports a staged copy under ignored `tmp/`; the normal main scene is
unchanged. `--smoke --seconds 0.3` checks exporting and the Jolt kernel without
claiming a throughput qualification. Full runs use five repeats, all robot/beam counts,
and parallel instances through the physical-core count. Raw results stay under
`tmp/`. See [M3 benchmark](docs/benchmark-m3.md) for exact commands, measurement
scope, historical comparison results, and the decision rule. Jolt 3D is confirmed;
the 2D runtime has been removed. See [native lidar comparison](docs/benchmark-native-lidar.md)
for the GDScript/C++ release comparison and reproduction commands. New runs measure Jolt only and report `target_met`
for full runs. `tools.report_m3` renders archived two-backend results only.

Milestone 4 starts real headless Worlds over ZeroMQ. Its tests include a
three-robot synthetic-ward rollout that must give bit-identical replies in separate
processes for the same seed. They also check substep kinematics against an
independent model, scans against corridor geometry with offset robot discs,
rejected requests that leave the World unchanged, and process exit behaviour:

```powershell
python -m unittest discover -s tests -p test_milestone4.py -v
```

Milestone 5 tests high-speed head-on approaches, a thin wall that a coarse step
would skip, the offset footprint sweeping while turning in place, body-height
filtering, terminated robots that remain obstacles, contact rejection at reset,
and identical replays of episodes with collisions:

```powershell
python -m unittest discover -s tests -p test_milestone5.py -v
```

Milestone 6 adds deterministic World-owned pedestrians. Headless tests cover
same-seed raw reply identity across processes, long wall/body-clear rollouts,
goal pauses, two-leg lidar ranges, continuous gait reversal, high-speed robot
contact, configurable avoidance and frozen-robot recovery, optional ground truth,
and rejected requests that preserve episode/RNG state:

```powershell
python -m unittest discover -s tests -p test_milestone6.py -v
python -m tools.benchmark_m6
```

The M6 benchmark measures typed Python step round trips with 20 pedestrians,
3 active stationary robots, 400 beams each, and ten 0.01 s physics steps.
Pedestrian observations are enabled to record mean speed and fraction moving.
Each repeat runs 3000 measured steps after warmup by default. It requires mean
crowd speed above 0.3 m/s and fraction moving above 0.5 over the repeat, and
rejects any 10 s window with mean speed at or below 0.05 m/s or fraction moving
at or below 0.1. A frozen crowd cannot produce a passing timing result. The
seed 1/2 regression additionally requires speed above 0.3 m/s and a moving
majority of definitely non-paused agents in every sliding 10 s window.
It adds a wide spawn zone to an in-memory synthetic-ward copy because the
default goals and small spawn zone cannot fit 20 bodies. It writes raw samples
under `tmp/benchmarks/`; this headless executable measurement is separate from
the exported-release M3 throughput qualification.

Doors are plausible, not exact. Swing doors open 90 degrees in the given
direction; sliding doors move by `slide_offset`. The compiler does not check
leaves against walls; occasional clipping is accepted.

Milestone 8 adds World-owned door leaves. Compare bare, open and cycling doors
with `python -m tools.benchmark_m8`. The benchmark reports median and 5th/95th
percentile round trips and flags median overhead above 20%.

See [World protocol v5](docs/protocol.md) for per-episode movable obstacles,
messages, collisions, errors, and a
Python example.

To run only the headless ray check against the generated map:

```powershell
New-Item -ItemType Directory -Force tmp/logs | Out-Null
& $env:GODOT_BIN --headless --path sim --log-file (Join-Path $PWD 'tmp/logs/milestone1.log') --script res://tests/ray_distance_test.gd -- --map res://generated/test_room.json
```

Success prints `MILESTONE_1_PASS: 13 rays` and exits with status 0. To inspect the
world with a simple overhead camera:

```powershell
& $env:GODOT_BIN --path sim
```

The overhead scene displays the Milestone 1 map. Milestone 2 provides the headless
kinematics API without adding robot visual nodes.

See [map spec](docs/map-spec.md) and [robot spec v1](docs/robot-spec.md) for the
source and compiled contracts and
[project brief](docs/project-brief.md) for architecture and later milestones.
Local references and previews belong under ignored `tmp/`; never copy or commit
reference images, photos, or PDFs into tracked paths.
