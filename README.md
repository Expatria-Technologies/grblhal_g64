# G64 path blending for grblHAL

Rounds the corners between lines in `G64` mode, so that the machine does not have to slow down as much. It is modelled on LinuxCNC's `G64`.

> **Status:** first version. It has been tested on a host against the real grblHAL parser, planner and step generator, but not on a machine.

## Use

| Command | Effect |
| --- | --- |
| `G64 P0.05` | Blend corners, staying within 0.05 (mm or inch, as set by `G20`/`G21`) of the programmed path |
| `G64` | Blend corners with no tolerance set. This removes up to a quarter of a line's length from a corner, so `P` is recommended |
| `G61` | Exact path, the default at power on |
| `G61.1` | Exact stop at the end of each move |

`Q` (merging of short lines) is accepted but not used yet.

These are passed on unchanged: arcs, moves with rotary or other extra axes, corners between a rapid and a feed move, spindle synchronized moves, constant surface speed, and laser moves where the power changes. `G61`, `G61.1` and `G64` are rejected while cutter compensation (`G41`/`G42`) is on.

Blending is off if `$11` (junction deviation) is 0, and in builds with kinematics other than cartesian or with jerk limited acceleration.

A tight tolerance can make a path with square corners slightly slower than `G61`. The corner speed is higher, but today's planner does not spend any time on changing direction.

## Build

Requires a grblHAL core with support for `grbl.on_motion_flush`: https://github.com/Expatria-Technologies/core/pull/8

1. Add this repository to the driver, for CMake builds with `target_link_libraries(... path_blending)`.
2. Build with `ENABLE_PATH_BLENDING` set to `1`.

The plugin is started by `plugins_init.h`. It works together with the [cutter compensation plugin](https://github.com/Expatria-Technologies/grblHALCutterComp), and blends the compensated path.

| Symbol | Default | |
| --- | --- | --- |
| `PATH_BLENDING_MIN_CHORD_STEPS` | 8 | Shortest line, in steps, used to approximate a blend |
| `PATH_BLENDING_MAX_CHORDS` | 16 | Maximum number of planner blocks per blend |

## How it works

One line is held back until the next one arrives. The corner is replaced by an arc that is tangent to both lines and output as short lines, with a speed limit that applies after feed override. The held line is released when the planner has to be empty, before other motion, and when the planner is about to run out of motion.

## License

GPL version 3 or later, see [COPYING](COPYING). Written from the published method, no LinuxCNC code is used.
