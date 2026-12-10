# Native simulation kernels build

## Scope

`native/src/kinematics.cpp` implements batched differential-drive integration in
portable C++17 using `double` buffers. It has no Godot dependency, nodes, physics
bodies, randomness, or coordinate conversions. `godot_kinematics.cpp` validates
the public inputs and connects `PackedFloat64Array` to the kernel. The registered
`CadenceKinematics` class is one stateless `RefCounted` service for the entire batch.

The existing `sim/robots/kinematics.gd` entry point loads and caches that service.
Its `advance(...)` arguments, output dictionary, command order, dt handling, error
behavior, and input immutability follow `docs/robot-spec.md`. The script contains
no motion calculations or numerical fallback. Loading is explicit, so tests do
not require opening the editor to create `.godot/extension_list.cfg` first.

`native/src/godot_lidar.cpp` implements `CadenceLidar`, a stateful RefCounted
service per query space. It uses Godot PhysicsServer3D and Jolt for ray queries;
proxy updates, beam loops, and scan assembly execute in C++. The public GDScript
adapter preserves the lidar interface in `docs/robot-spec.md`. Explicit close
and native destruction release RIDs and shape references. The coordinate basis
is supplied by `sim/bridge/frames.gd` and applied by `sim/bridge/native_frames.hpp`;
the native code does not define another axis mapping.

Lidar groups large maps by 8 m planar tiles, with up to 64 box shapes per
static body. Boxes larger than a tile use their own body to keep broad-phase
bounds local. Boxes above, below, and crossing the scan plane use separate
batches. Maps of up to 512 boxes use single-box bodies when they fit the
configured capacity. Robot query proxies have separate bodies so each robot
can exclude itself. The capacity check reads
`physics/jolt_physics_3d/limits/max_bodies` and budgets for static batches,
configured robots, one body per moving leaf, and the default area. Configuration queries each
installed shape in Jolt to verify that it is visible before exposing the space
to scans.

`native/src/collision.cpp` implements swept robot collision checks in portable
C++17 without Godot types: conservative advancement along each robot's arc from
`kinematics.cpp`, against a uniform-grid index of body-height map boxes and
other robots' discs. `godot_collision.cpp` registers `CadenceCollision`, which
`sim/world/collision.gd` loads; the contract is in `docs/protocol.md`.

`native/src/pedestrians.cpp` implements portable C++17 World-owned pedestrians:
per-ID counter-based randomness, deterministic inflated-grid routing, fixed-order
ORCA-style local velocity constraints, and swept body-separation guards.
`godot_pedestrians.cpp` registers `CadencePedestrians`; `sim/world/pedestrians.gd`
is the thin wrapper. Episode forks share only immutable navigation data and copy
all mutable agent state. The collision kernel also evaluates the continuous gait
paths from this core; lidar receives explicit leg-center snapshots. The extension
build includes these sources automatically through CMake.

The portable panel geometry in `doors.hpp` is shared by collision, sensing
and pedestrian navigation. `godot_doors.cpp` registers `CadenceDoors` for
commands, episode forks, guarded motion and snapshot observations.

For routing diagnostics, set `CADENCE_ROUTE_PROFILE` to a writable file path.
Each route call writes expanded-cell count, simplification visibility-query
count and elapsed milliseconds. Configure starts a new file. Diagnostic time
never affects simulation decisions or observations. Leave the variable unset
for throughput measurements.

All classes share the existing `cadence_kinematics` library name and descriptor,
so build commands and deployment paths stay unchanged.

## Dependencies and compatibility

- CMake 3.25 or newer.
- Python 3 for generating godot-cpp bindings.
- A C++17 compiler and a build tool supported by the selected CMake generator.
- Standard Godot 4.7.1.

### Validated environments

| Platform | Godot | Python | CMake | Compiler | glibc |
| --- | --- | --- | --- | --- | --- |
| Windows x86_64 | 4.7.1.stable.official.a13da4feb | 3.11.6 | 3.28.2 | MinGW GCC 13.2.0 | Not applicable |
| Arch Linux x86_64 | 4.7.1.stable.official.a13da4feb | 3.11.16 | 4.4.4 | GCC 16.2.1 | 2.44 |

The Arch validation used commit `6ca0d76ba0b2fe3b3a9dbc3b66e27f30cc969d7a`.
All 37 tests passed, including native `.so` loading without editor import caches,
missing-library rejection, independent motion checks, and batch/single-robot
bit identity. Dynamic dependency checks passed with no missing libraries;
`ldd` listed `libm.so.6`, `libc.so.6`, the ELF loader, and the Linux vDSO.
Windows also passed all 37 tests. These are functional validation results,
not throughput benchmark results. macOS remains unvalidated.

### Pinned bindings

CMake FetchContent downloads official godot-cpp revision
`e83fd0904c13356ed1d4c3d09f8bb9132bdc6b77` (`godot-4.5-stable`) and verifies
archive SHA-256 `579af30c5f62c1084edb28216788188227d80a583f0114463699ac4edd22140f`.
No third-party sources are vendored into tracked paths. The dependency revision
and hash live in `native/CMakeLists.txt` and must be updated together.

The extension targets the 4.5 API and declares minimum compatibility 4.5; the
project's tested runtime remains 4.7.1. Godot supports extensions built against
older minor APIs on newer engines. See the official
[godot-cpp compatibility policy](https://github.com/godotengine/godot-cpp#compatibility).

The bindings use `GODOTCPP_PRECISION=single` for the standard engine's `real_t`
ABI. Robot state still uses `double` and `PackedFloat64Array` throughout. A
double-precision custom engine requires matching binding settings and separate
validation. The binding profile includes RefCounted, the 3D physics query and shape classes,
and their dependencies. OS is also included because godot-cpp's internal verbose
logging requires it.

## Build on Windows

From the repository root, with CMake, Python, `g++`, and `mingw32-make` on `PATH`:

```powershell
cmake -S native -B build/native -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native --parallel 4
```

The first configure needs network access to download the dependency; subsequent
builds reuse the ignored build tree. Compiler selection is cached by CMake. Use
a separate build directory if changing compilers or generators.

For an offline build with an existing checkout of the pinned revision:

```powershell
cmake -S native -B build/native -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_SOURCE_DIR_GODOT_CPP=C:/path/to/godot-cpp
cmake --build build/native --parallel 4
```

The output is `sim/native/bin/cadence_kinematics.dll`. MinGW's C++ runtime is
linked statically through godot-cpp's build settings. The validated DLL depends
only on Windows system libraries, so MinGW runtime DLLs are not required beside it.
The `.gdextension` descriptor is tracked; binaries, dependency downloads, and
build caches are ignored and must be rebuilt after checkout. Map and robot JSON
remain committed generated data and are still written only by the asset compilers.

Restart Godot after rebuilding; hot reload is disabled. On Windows, a running
process that has loaded the DLL must be closed before replacing it.

## Build on Arch Linux

The following configure and build commands were used for the Arch validation.
Run them from the repository root with an active Python virtual environment
containing the dependencies in `requirements.txt`. CMake, Ninja, and GCC must be
available on `PATH`; `VIRTUAL_ENV` identifies the active environment.

```bash
cmake -S native -B build/native-linux -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python"

cmake --build build/native-linux --parallel 4
```

The output is ignored `sim/native/bin/cadence_kinematics.so`. Set `GODOT_BIN` to
the local Godot executable, then reproduce the acceptance and dependency checks:

```bash
"$GODOT_BIN" --headless --version
python -m unittest discover -s tests -v
ldd sim/native/bin/cadence_kinematics.so
git rev-parse HEAD
```

Use a separate build tree for each platform or toolchain. The dependency download
and checksum verification are the same as on Windows. CMake also configures macOS
library paths in the descriptor, but macOS build and execution are unvalidated.

## Linux binary portability

Build on each target machine or in a build environment targeting that machine's
ABI, then run the headless tests there. Treat the Arch-built `.so` as validated
for the recorded Arch environment. A binary built on a rolling-release distro
must not be assumed to load on older distributions, including Ubuntu LTS.

The binary's runtime requirements depend on the build environment, linked
libraries, and referenced symbol versions. The recorded glibc 2.44 identifies
the tested environment; it is not an established minimum runtime version.
The Arch artifact dynamically depends on glibc/libm. Its `ldd` output does not
include a dynamic `libstdc++` dependency: the pinned godot-cpp Linux build defaults
to static libgcc/libstdc++ linkage. Builds that disable that setting must also
satisfy the dynamic C++ runtime's symbol-version requirements. See the
[GCC C++ library ABI policy](https://gcc.gnu.org/onlinedocs/libstdc++/manual/abi.html)
and the pinned [godot-cpp Linux build settings](https://github.com/godotengine/godot-cpp/blob/e83fd0904c13356ed1d4c3d09f8bb9132bdc6b77/cmake/linux.cmake).

Static C++ runtime linkage does not establish compatibility with older glibc
environments. Keep native binaries out of Git and build on or for each target
environment. A future shared artifact must be built for an explicit compatibility
baseline and validated on its intended targets before reuse.

## Validation

Set `GODOT_BIN` as described in the README, then run:

```powershell
python -m unittest discover -s tests -v
```

The existing independent motion expectations exercise the C++ implementation.
The runner checks both native class registration and the extension manager's
loaded state, and prints `NATIVE_KINEMATICS: CadenceKinematics`. Repeated identical
inputs and batch versus scalar execution must match in bytes. Cross-compiler and
cross-platform bit identity is not promised. The kernel is compiled without
fast-math or floating-point contraction; motion tolerances are unchanged.

Isolated-project tests copy only the entry point, test harness, descriptor, and
compiled library into a temporary project without an editor cache. One test
requires successful native execution; another omits the library and requires a
nonzero exit with a build instruction. Invalid buffer lengths, non-finite values,
and invalid motion limits are also tested at the native boundary.

The C++ lidar is validated on Windows only; the recorded Arch run covers M1/M2,
not the expanded physics bindings. Rebuild and rerun the full suite on each target.
The lidar tests verify native registration, loading without caches, rejection of
a missing library, geometry, snapshot updates, and resource lifecycle. The Windows
build passes all 55 tests. See `docs/benchmark-native-lidar.md` for a focused release
comparison; the historical 2D/Jolt selection remains in `docs/benchmark-m3.md`.

## Client core

`client/` builds the internal C++17 `fleetsim_core` static library separately
from the Godot extension. Its first configure fetches SHA-256-pinned
libzmq 4.3.5, msgpack-cxx 7.0.0, the nlohmann/json 3.11.3 single header,
yaml-cpp 0.8.0 and Ryu 2.0.
libzmq is static, with CURVE, drafts, tests and tools disabled. MinGW also
disables libzmq's Unix-domain IPC detection. The World endpoint uses TCP.
msgpack-cxx is header-only without Boost. JSON objects retain their input key order.
yaml-cpp is static and loads noise and obstacle catalog YAML. Ryu provides the shortest round-trip
decimal digits for the Python-compatible incident index.

Run the Windows build and unit tests from the checkout root. Put MinGW and
CMake on `PATH` first.

```powershell
cmake -S client -B build/client -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/client --parallel 4
ctest --test-dir build/client --output-on-failure
```

The Linux build uses GCC, CMake and Ninja.

```bash
cmake -S client -B build/client -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/client --parallel 4
ctest --test-dir build/client --output-on-failure
```

For parity tests, build the native Godot extension for the current platform
and set `GODOT_BIN` to the Godot console executable when it is outside `PATH`.
Install the Python dependencies from `requirements.txt` before running parity.

```text
python -m unittest tests.test_client_core -v
```

The tests find `fleetsim_core_run` and `fleetsim_abi_run` under `build/client`.
Set `FLEETSIM_CORE_RUN` to the executable path for a different build directory.
The ABI driver defaults to the same directory. Set `FLEETSIM_ABI_RUN` to override it.
Use separate build directories when generators share a checkout.
The driver accepts a scenario JSON and an output MessagePack path. The
optional `--requests` flag includes the encoded requests alongside results.
Scenarios can provide a noise YAML path or inline noise object and a recorder
directory with `keep` and `include_scans` options. CTest checks the random
streams, lidar quantization, noise validation and recording encodings.
Python parity compares protocol requests, ground truth and recorded files
exactly. It applies the sensed-value comparison in [the API design](api.md#determinism)
and verifies exact repeatability across two core runs.

The launcher resolves Godot using the explicit option, `GODOT_BIN`, then
`PATH`. It resolves the Godot project using the explicit option,
`FLEETSIM_SIM_DIR`, then `sim/` in the source checkout used for the build.
`fleetsim::core::World::connect` attaches to an endpoint without starting a
process. A request timeout closes that connection. Reuse the same
`Observation` to retain its vector capacity across successful steps.
Attach an `EpisodeRecorder` before configure to record the configuration for
the next reset. The recorder expects one writer per directory. A recording
failure stops recording and the World call still returns its result. Read the
failure through recorder status or close.

## C library

The client build also produces `fleetsim.dll` and its MinGW import library,
or `libfleetsim.so` with soname `libfleetsim.so.0.1`. Install the shared library
and its public C99 and C++17 headers to a prefix from the checkout root.

```sh
cmake --build build/client --parallel 4
cmake --install build/client --prefix build/fleetsim-install
```

Add the install prefix to `CMAKE_PREFIX_PATH` when configuring a consumer.
On Windows, make the installed `bin` directory available on `PATH` for runtime
DLL lookup. A consumer links the imported target.

```cmake
find_package(fleetsim CONFIG REQUIRED)
add_executable(my_program main.c)
target_link_libraries(my_program PRIVATE fleetsim::fleetsim)
```

The installed C++ header is `<fleetsim/fleetsim.hpp>`. It uses the shared
library through `<fleetsim.h>`. Observation views borrow from their observation
handle until reuse or free. Free configure helper strings with
`fsim_string_free` and free each handle with its matching function.
`fsim_map_load` reads a compiled map, and `fsim_world_map` returns the map of
the last successful configure. Each returns an immutable map handle that does
not depend on the World; several threads may read it at once, and its views
borrow from it until it is freed.

Set `GODOT_BIN` to the Godot console executable and run
`ctest --test-dir build/client --output-on-failure`. The C99 program exercises
launch, configuration, recording, stepping and all observation views. CTest
also runs the C++ API example, two independent Worlds on separate threads,
ABI boundary tests and a separate installed consumer in both languages.
`map_c99` lists the points, doors and zones of the synthetic ward without a
World, and `map_world` checks the World's map across configures.
The World integration tests skip when `GODOT_BIN` is missing. Set
`FLEETSIM_SIM_DIR` when using a Godot project built outside the source checkout.

## Python package

The `fleetsim` package in `python/` is pure Python over the shared library
through `ctypes`; numpy is its only dependency. For development, put `python/`
on `sys.path` and point `FLEETSIM_LIBRARY` at the built library.

```sh
export FLEETSIM_LIBRARY=build/client/fleetsim.dll   # libfleetsim.so.0.1 on Linux
PYTHONPATH=python python -c "import fleetsim"
```

Build a wheel with the pinned scikit-build-core. On Windows the build uses
MinGW Makefiles, so put MinGW first on `PATH` and call the host Python by its
full path. The wheel build sets `FLEETSIM_BUILD_TESTS=OFF` and builds only
the library. The wheel is tagged `py3-none-<platform>` and holds the package and
the library only; Godot and `sim/` are found at run time as in Packaging of
`docs/api.md`.

```sh
python -m pip wheel ./python --no-deps -w build/wheels
python -m pip install build/wheels/fleetsim-0.1.0-py3-none-<platform>.whl
```

`tests/check_wheel.py WHEEL` installs a wheel into a fresh virtual environment
under `build/wheel-check`, then runs one episode from outside the checkout with
`PYTHONPATH` and `FLEETSIM_LIBRARY` removed. It needs `GODOT_BIN`.

`python -m unittest tests.test_python_binding -v` tests the binding against the
library in `build/client`, or `FLEETSIM_LIBRARY`. The client-core parity tests
run every scenario through `tests/binding_run.py` as well as the core and ABI
drivers. Both need `GODOT_BIN` for World tests.

`Map.load(path)` and `World.map()` copy a compiled map into Python objects.
`python -m unittest tests.test_map_queries -v` compares the C++ binding,
through `fleetsim_map_dump` next to the library or `FLEETSIM_MAP_DUMP`, the
Python binding and the map JSON itself, including the World's map after each
configure. That comparison also needs `GODOT_BIN`.
