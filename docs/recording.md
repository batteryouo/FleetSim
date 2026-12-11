# Episode recording

Training and demonstrations run the World headless. `env.EpisodeRecorder`
stores episodes compactly with an index of incidents, so a replay viewer can
jump straight to them and an episode can be re-simulated from its seed and
actions. Recording is opt-in and lives entirely in the Python client; the World
receives ordinary protocol v5 requests.

## Usage

```python
from env import EpisodeRecorder, World, list_episodes, load_episode

recorder = EpisodeRecorder("runs/eval", keep="all", include_scans=False)
with World.launch(recorder=recorder) as world:
  world.configure(map_data, spec, ["r0"], pedestrians={"count": 20})
  observation = world.reset(seed=7, poses={"r0": (1, 0, 0)})
  observation = world.step({"r0": (0.5, 0.0)})
  recorder.mark("stuck", robot="r0", seconds=4.0)

for index in list_episodes("runs/eval", kinds=["collision", "mark"]):
  episode = load_episode(index["path"])
```

`World(transport, recorder=...)` attaches a recorder to an existing connection.
The recorder hooks `World.request`, so raw requests are recorded too. Attach it
before `configure`; a reset without a recorded configuration raises
`RuntimeError`.

## Optional ground truth

Episodes always contain pedestrian poses. When a configure request enables
pedestrians with `observe` absent or `false`, the recorder sends `observe: true` and
removes `pedestrians` from every reply before the caller sees it, so raw replies
and typed observations match an unrecorded run. Observation does not affect the
simulation. Other `observe` values are sent unchanged for the World to
validate. Obstacle options follow the same observe rule. If obstacles are
configured, the recorder stores their poses on the reset frame and removes
them from the caller's reply when observation was disabled. The stored
configuration contains the caller's original request plus the local noise spec
under `noise`, with `null` when noise is disabled.

## Directory layout

```text
<directory>/configs/<id>.msgpack        configure request plus client noise spec
<directory>/episodes/<NNNNNN>.msgpack   header, then one frame per reset or step
<directory>/episodes/<NNNNNN>.json      incident index
```

`<id>` is the first 16 hex digits of the SHA-256 of the stored configuration's
MessagePack bytes. Identical configurations share one file. Episode numbers
continue after the highest existing number. All files use MessagePack (episodes
are a stream of maps) or JSON, with REP-103 frames and SI units.

An episode starts at a successful reset and ends at the next reset or configure,
at `World.close()`, or at `EpisodeRecorder.close()`. The index is written when
the episode ends. The reader ignores a truncated final frame and rebuilds the
index when the JSON file is missing or its `frames_bytes` does not match the
episode file.

## Header and frames

Header: `format` (`"fleetsim-episode"`), `format_version` (3), `protocol` (5),
`config`, `seed`, the reset `poses`, and any explicit reset `doors` and `obstacles`.

Frame: `step`, `time`, `robots` (`pose`, `velocity`, `terminated`, plus `scan`
when `include_scans` is true or client noise is configured), `pedestrians`
(`pose`, `velocity`, `legs`) when
the World has pedestrians, `doors` (`state`, `fraction`, `blocked`) for the doors
whose state changed since the previous frame (every door in the reset frame),
`events` as replied, `marks`, and for step frames the request's `actions` and, when sent,
`door_commands`. The `actions` of frame *k* produced frame *k* from frame *k-1*.
Robots appear while they are active, as in the replies. Files hold no
wall-clock values, so a repeated run writes byte-identical episodes.

`load_episode` expands `doors` so every returned frame holds all doors.
Without client noise, scans are off by default because they dominate the size
and re-simulation can reproduce them. With client noise, only ground truth is
stored. Iterate `episode.sensed()` to recompute a map of robot IDs to sensed
observations for each frame from the recorded scans, poses, seed and noise spec.
Episodes without noise yield empty maps. See [Client-side sensor noise](noise.md).

When configured, `obstacles` appears only on the reset frame, with IDs mapped to
{type, pose: [x, y, yaw]}. The Python loader also reads versions 1 and 2.
Version 1 has no obstacle poses. Both legacy versions omit the noise spec.

## Incident index

Fields: `format_version`, `config`, `seed`, `steps`, `duration_s`, `robots`,
`terminated`, `pedestrians` (count), `frames_bytes`, and `events` sorted by step
and time. Each event is `{kind, step, time, robot, detail}`:

| Kind | Source | `detail` |
|---|---|---|
| `collision` | each complete World collision event; `time` is the contact time | `with`, `other` |
| `termination` | the step whose reply first marks a robot terminated | empty |
| `door_blocked` / `door_unblocked` | rising / falling edge of a door's `blocked` flag | `door` |
| `mark` | `EpisodeRecorder.mark(label, robot=None, **data)` on the latest frame | `label`, `data` |

A complete collision event has `type: "collision"`, string `robot`, `with` and
`other`, and a numeric `time`. Other events, including kinds added to the
protocol later, are kept unchanged in their frame's `events` but are not
indexed. The viewer derives its markers by the same rule.

With `keep="incidents"` an episode is deleted when it ends unless it has a
`collision`, `termination`, `door_blocked` or `mark` event.

## Replay viewer

```text
python -m tools.replay runs/eval/episodes/000001.msgpack
python -m tools.replay runs/eval --incidents     # first episode with an incident
```

The Godot viewer reads v1, v2 and v3 recordings directly and displays the
recorded ground truth.

`sim/viewer/replay.gd` draws map primitives as boxes, door leaves from their
motion and recorded fractions, robots from their spec footprint, pedestrians as
bodies with two legs, trails, and recorded scans. Poses and fractions are
interpolated between frames. A timeline shows incident ticks; `N` and `P` jump
to three seconds before the next or previous incident and follow its robot.
`H` lists the other keys. The viewer derives its incident list from the frames,
so truncated episodes still show markers. `--check PATH` writes a JSON snapshot
of the scene at `--time` and exits, for headless tests. Site-specific visuals
can subclass the viewer and override `build_static` and `build_doors`, or reuse
its static `read_episode` and `derive_incidents` and its `Timeline` control. The viewer draws
obstacles using the configured catalog, the reset poses and a separate color.
The headless snapshot lists each obstacle's part centers, sizes and yaws in REP-103.

## Re-simulation

```text
python -m tools.resimulate runs/eval/episodes/000001.msgpack
```

Re-runs the stored configuration, seed, reset poses, door layout and explicit
obstacle overrides, then every recorded action and door command. It compares
robots, pedestrians, doors, obstacles and
events exactly, prints `identical` and exits 0, or prints the first divergent
step and field and exits 1. The checker compares ground-truth scans when present
and excludes client noise from the World request. Determinism holds only on
the same build and machine (see `docs/protocol.md`), so keep full episodes when results must
survive an upgrade.
