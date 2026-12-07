# Client-side sensor noise

Pass a noise spec to the Python client to expose sensed lidar and odometry
beside the World ground truth.

```python
from env import World
from env.noise import load_noise

noise = load_noise("spec/noise/a100.yaml")
with World.launch() as world:
  world.configure(map_data, robot_spec, ["r0"], noise=noise)
  robot = world.reset(seed=7, poses={"r0": (1, 0, 0)}).robots["r0"]
  scan = robot.sensed.scan
  odometry = robot.sensed.odometry
  true_pose = robot.pose
```

Use `robot.sensed` for policy inputs and the original pose, velocity and scan
for rewards and evaluation. Without a noise spec, `robot.sensed` is `None`.
Scan range arrays are read-only. The World and protocol v5 return ground truth.
Clients bypassing `env.World`, and calls to `World.request`, see ground truth.
Successful raw resets and steps still advance the client's noise model so raw
and typed calls may be mixed. A successful raw configure disables client noise.

## Spec

The noise spec has version 1, with required `lidar`, `odometry` and
`provisional` fields. All model fields in `spec/noise/a100.yaml` are required.
Standard deviations and resolution are finite and nonnegative.
`dropout_probability` is in [0, 1). The loader rejects duplicate keys,
unknown or missing fields, and unsupported versions. Provisional paths
are unique dot-separated paths that exist in the spec.

The A100 Gazebo ray sensor supplies 0.01 m for both `range_stddev` and
`resolution`. The range-dependent slope and dropout are set to zero.
The Gazebo differential drive plugin defines no odometry noise. The odometry
values are typical estimates and are marked provisional.

## Random streams

Each draw depends on the episode seed, robot ID, channel, step and index.
The four channels are `lidar_dropout`, `lidar_range`, `odometry`, and
`odometry_bias`. Compute `base` by XORing the seed with the FNV-1a 64-bit hash
of the UTF-8 bytes of `robot_id + "/" + channel`. The hash uses offset basis
`0xcbf29ce484222325` and prime `0x100000001b3`.

For an index `i < 2**32`, the stream word is
`mix64(base + 0x9e3779b97f4a7c15 * (step * 2**32 + i + 1))` with unsigned
64-bit wraparound. `mix64` is the SplitMix64 finalizer in
`native/src/random_stream.hpp`. A uniform draw is the high 53 bits times
`2**-53`. Normal draw `j` uses uniforms `u1`, `u2` at indices `2*j` and
`2*j+1` in the Box–Muller expression
`sqrt(-2 * ln(1 - u1)) * cos(2*pi*u2)`. Reset uses step zero.
Robot order, robot count and skipped lidar beams do not shift any stream.
Floating-point results are reproducible on the same NumPy and platform build.

## Lidar range

Only finite beams are processed. First, compare the beam's `lidar_dropout`
uniform against the dropout probability and set dropped beams to positive
infinity. For other finite beams, add a `lidar_range` normal draw scaled by
`range_stddev + range_stddev_per_meter * true_range`. Both channels index
draws by the original beam number. With positive resolution, round to the
nearest multiple, with exact ties rounded to the even multiple. Values above
the scan maximum become positive infinity and values below the minimum become
negative infinity, following REP-117. Original infinities and scan metadata
remain intact. A zero lidar spec preserves the original range bytes.

## Odometry

At reset, odometry starts at the true pose with zero velocity. The first two
`odometry_bias` normal draws give constant linear and angular scale biases
after multiplication by their respective scale standard deviations.

At each step, express the true pose increment in the previous true robot frame
and normalize its angular difference. The translation vector is multiplied by
`1 + linear_bias` and receives noise along its own direction when its length
is nonzero. The turn is multiplied by `1 + angular_bias`. The translation and
rotation standard deviations are each the sum of a term proportional to the
true translation length and a term proportional to the absolute true turn.
Use the first two `odometry` normal draws for translation and rotation,
respectively. Compose the result in the previous odometry frame and normalize
its yaw to (-pi, pi].

Sensed velocity is the signed noisy translation length and noisy turn each
divided by the control period. Translation is negative when its noisy forward
component is negative. This is a period mean, while the World velocity is the
final physics substep value. Stationary robots do not accumulate drift.
Terminated robots receive sensed data on their final observation.

## Recorded episodes

`Episode.sensed()` yields a map of robot IDs to sensed observations in frame
order. Noise-enabled recordings retain their config and true scans so the
client can recompute the same values. Re-simulation compares World ground
truth. See [Episode recording](recording.md).
