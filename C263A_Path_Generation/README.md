# UCLA Writing Path Generator

MAE C263A - Delta Robot Final Project

## Overview

This MATLAB module generates Cartesian writing trajectories for hollow bold "UCLA" letters.

The output is a timed, piecewise-linear path. The Delta wall simulator interpolates it at video frame times. Keep contour closures, lifts, travel endpoints, and any explicitly timed holds when processing the path.

## Files

- `generateUCLAPath.m`: Reusable path generation function
- `demoUCLA.m`: Demo and basic validation
- `UCLA_path.csv`: Generated trajectory data
- `UCLA_preview.png`: Visualization of the output

## How to Run

1. Open MATLAB.
2. Set the current folder to `C263A_Path_Generation`.
3. Run `demoUCLA.m`.
4. Inspect the generated CSV file and plots.

No additional MATLAB toolbox is required.

## Parameters

- `width`, `height`: Letter dimensions in mm
- `thickness`: Stroke thickness for U, C, and L
- `gap`: Space between letters in mm
- `spacing`: Maximum distance between samples in mm. Defaults to `Inf`, which emits timed segment endpoints. Curved outlines retain their sampled vertices.
- `penLift`: Distance away from the paper in mm
- `drawSpeed`: Writing speed in mm/s
- `travelSpeed`: Pen-up travel speed in mm/s
- `liftSpeed`: Pen raising/lowering speed in mm/s

For the current U geometry, `height >= width/2` is required.

Use positive real scalars. Only `spacing` also accepts `Inf`.

## Output Format

The trajectory table contains:

`time_s, x_mm, y_mm, z_mm, penDown, contourId`

Coordinates are defined in a local paper frame:

- X: Horizontal
- Y: Vertical
- Z: Away from the paper

`penDown = 1` indicates drawing contact.

`penDown = 0` indicates non-drawing motion.

## Current Limitations

- Only UCLA letter outlines are supported.
- Velocity is piecewise constant.
- Acceleration and jerk constraints are not implemented.
- Robot workspace and collision checks are not implemented.
- No inverse kinematics or motor control is included.
- The wall placement and scale are configured in the simulation folder.

This is a preliminary trajectory generator for team integration, not a ready-to-run robot controller.
