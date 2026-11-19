# Delta wall-writing simulation

The simulator uses circular platforms, acceleration-limited motion, and a home-to-writing-to-home sequence. The provided Word notes and sample diagnostics describe the original implementation.

Open MATLAB from this folder and run the UCLA input:

```matlab
cfg = wallWritingConfig();
cfg.writingYaw = 90;
makeDeltaUCLAVideo("../C263A_Path_Generation/UCLA_path.csv", cfg);
```

Set the wall heading to 0, 90, 180, or −90 degrees for +X, +Y, −X, or −Y respectively. The simulator finds a reachable placement and renders the selected flat wall. The CSV is in paper coordinates. X is across the paper, Y is up, and Z is lift off the paper. Lift moves away from the wall along its normal. The writing plane dimensions are scaled for reach and the CSV lift distance is kept in millimeters. The horizontal pen points toward the selected wall and its mount drops below the moving disk. The video displays XYZ frames for all four motors.

The CSV must contain `x_mm`, `y_mm`, and `z_mm` and include at least one nonzero drawing stroke. Optional `time_s` timestamps must be increasing. Optional `penDown` marks contact, and `contourId` separates strokes. The generator in `C263A_Path_Generation` writes the full sampled path. Generate the compact path from that folder so MATLAB resolves the intended `generateUCLAPath.m`. Run `makeDeltaUCLAVideo()` to use the built-in UCLA path instead.

## Motion and outputs

Imported paths use the same Cartesian acceleration and corner planner as the built-in path. Stationary runs keep their first and last timestamp. Moving samples remain intact. The CSV's timed holds are retained and each move block takes at least its original duration. Individual waypoint timestamps can shift. The joint retiming pass can increase the whole writing duration further to meet sampled joint speed and acceleration estimates. All limits and geometry settings are editable in `wallWritingConfig.m`. Use `cfg.profileCsvMotion = false` to interpolate the original CSV times directly and `cfg.autoSlowWritingForJoints = false` to disable joint-based time scaling.

The simulator exports an MP4, joint trajectory CSV, diagnostic CSV, and wrist-motion plot. Set `cfg.renderVideo = false` to check the motion and export the joint data without encoding a video. The configured limits are simulation values. Validate brackets, collisions, and actuator calibration against the physical robot.
