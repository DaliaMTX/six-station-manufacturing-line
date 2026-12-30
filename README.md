# Six-station manufacturing line in CoppeliaSim

A simulated production line with four robots: feeding, machining, inspection, assembly, laser welding and palletizing.
Two versions are compared: Robot 1 with a single gripper and with a double gripper.
In one simulated hour (after a 5 min warm-up) the output rises from 97 to 124 good parts, with no collision found in either run.

![Line in CoppeliaSim](results/proof/coppeliasim_window.png)

[Watch the video (1 minute, no sound)](docs/line_video.mp4)

| Station | Work | Equipment |
|---|---|---|
| 1 Feeding | Blanks from a magazine, belt, stop at the pick point | pusher, 4 sensors, light curtain |
| 2 Machining | Two CNC machines loaded by one robot | Robot 1, double gripper, vises, doors |
| 3 Inspection and sorting | Measures the diameter, good and bad parts go to different belts | Robot 2, laser gauge |
| 4 Assembly | Part is clamped, a cover is placed on top | Robot 3, side clamps, cover magazine with lift |
| 5 Laser welding | Closed cell welds the cover on four sides | shutters, moving laser head, warning lamp |
| 6 Palletizing | 24 parts per pallet, sheets between layers | Robot 4, tool changer (gripper / vacuum), muted light curtains |

| File | What it is |
|---|---|
| line_before.ttt | Line with the single gripper on Robot 1 (before) |
| line_after.ttt | Line with the double gripper on Robot 1 (after the improvement) |
| line_viewer.html | 3D viewer with the recorded runs (needs internet for the 3D library) |
| docs/line_video.mp4 | Video (1 minute, no sound) with the cycle time of each station |
| docs/cycle_time_screen.png | Cycle time screen |
| results/before_after.csv | Measured station times, output interval, parts per hour |
| results/vv_results.csv | Verification and validation cases: limit, measured value, result |
| results/vv_criteria.md | Pass limits, written before the test runs |
| results/notes_*.txt | Stop times, stop during a weld, safety test |
| results/log_validation_stops_complete.csv, val2_part_destinations.csv | VAL-2 run for 840 s: every one of the 27 parts followed to its final place (the 700 s log is the first part of the same test) |
| results/proof/ | Screenshots and logs: collision-free operation and one complete cycle |
| results/log_*.csv | Event logs of the runs (time in s, event, part number, detail) |
| source/ | Lua scripts that build and control the line |

## Run it
1. Open `line_after.ttt` in CoppeliaSim Edu 4.10 and press Start.
2. The panel shows the running move of each robot (speed v, zone z, tool) and the collision check. It has four buttons: E-STOP, Break light curtain, Reset, Refill feeder.
3. The feeder holds 14 blanks and the cover magazine 20 covers. Press Refill feeder when the panel shows LOW; it fills both.

## Assumed values (not taken from a real machine)
CNC 1 machining 7 s, CNC 2 machining 6 s, doors 1 s, inspection 3 s, 10 % bad parts,
cover clamping 0.25 s, laser weld 4.8 s plus shutters 1 s, 
grip 0.35 s, release 0.30 s, tool lock 0.40 s, conveyor 0.38 m/s, robot speed limits below the ABB IRB 4600 maximum.

## Simplifications
- Motion is kinematic: gravity, gripping force and cutting force are not simulated.
- Inspection uses a diameter value given to each part number. Both runs get the same parts.
- The collision check compares each robot (arm, gripper, held part) with the other robot in reach, parts, tool stand and
  all fixed objects within 3 m, every 40 ms. A robot is not checked against its own links.

## The hour runs
Both versions ran for 65 min of simulated time with the collision check on. The first 5 min are left out of the figures.
Finished parts are counted when they are on the pallet.

## Good to know
- Robot 1 is the bottleneck before and after the change; it needs less time per part afterwards.
- Every stop also switches the laser off. After the reset the weld continues where it stopped; on a real machine such a part would be checked or scrapped.
- Robot 4 is more than 8 m from Robots 1 and 2, so these pairs are left out of the collision check.
- Rebuild a scene in the CoppeliaSim Lua sandbox: DIR='<path of source>'; DOUBLE_GRIPPER=true; OUTFILE='<new file>.ttt'; dofile(DIR..'/build_line.lua')
- Simulation only: no part of this line was tested on real machines.
- Built with the help of an AI assistant (Claude).
