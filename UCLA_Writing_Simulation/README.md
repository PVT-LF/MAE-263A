# Delta wall-writing simulation

The simulator uses circular platforms, acceleration-limited motion, and a home-to-writing-to-home sequence. The provided Word notes and sample diagnostics describe the original implementation.

Open MATLAB from this folder and run the UCLA input:

```matlab
cfg = wallWritingConfig();
cfg.writingYaws = [0 90];
makeDeltaUCLAVideo("../C263A_Path_Generation/UCLA_path.csv", cfg);
```

Set `writingYaws` to a vector of wall headings. Use 0, 90, 180, or −90 degrees for +X, +Y, −X, or −Y respectively. The default sequence writes on +X and then +Y. It returns to the same central home pose between walls, so wrist rotations are visible and the robot avoids sweeping between walls near the paper. Completed wall ink stays visible in the fixed camera view. Use a single heading such as `cfg.writingYaws = 0` for one wall. The CSV is in paper coordinates. X is across the paper, Y is up, and Z is lift off the paper. Lift moves away from the wall along its normal. The writing plane dimensions are scaled for reach and the CSV lift distance is kept in millimeters. The horizontal pen points toward the selected wall and its mount drops below the moving disk. The video displays XYZ frames for all four motors.

The CSV must contain `x_mm`, `y_mm`, and `z_mm` and include at least one nonzero drawing stroke. Optional `time_s` timestamps must be increasing. Optional `penDown` marks contact, and `contourId` separates strokes. The generator in `C263A_Path_Generation` writes the full sampled path. Generate the compact path from that folder so MATLAB resolves the intended `generateUCLAPath.m`. Run `makeDeltaUCLAVideo()` to use the built-in UCLA path instead.

The initial wrist heading is set by `initialYaw`. It defaults to 180°, and M4 rotates about world Z toward the first wall while M1–M3 remain at their home angles.

## Motion and outputs

Imported paths use the same Cartesian acceleration and corner planner as the built-in path. The CSV contains the full sampled motion. Consecutive rows with identical positions and pen states keep their first and last timestamps. The exported motor CSV applies the same rule to runs of identical joint angles. Moving samples and timed dwell durations are retained. The CSV's timed holds are retained and each move block takes at least its original duration. Individual waypoint timestamps can shift. The joint retiming pass can increase the whole writing duration further to meet sampled joint speed and acceleration estimates. All limits and geometry settings are editable in `wallWritingConfig.m`. Use `cfg.profileCsvMotion = false` to interpolate the original CSV times directly and `cfg.autoSlowWritingForJoints = false` to disable joint-based time scaling.

The simulator exports an MP4, joint trajectory CSV, diagnostic CSV, and wrist-motion plot. Set `cfg.renderVideo = false` to check the motion and export the joint data without encoding a video. The configured limits are simulation values. Validate brackets, collisions, and actuator calibration against the physical robot.
