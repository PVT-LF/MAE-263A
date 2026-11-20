# Delta wall-writing simulation

Set MATLAB's current folder to `Simulation`. The three public commands are `simulationConfig`, `generatePathCsv`, and `simulateWriting`.

```matlab
config = simulationConfig();
simulateWriting("data/ucla_positions.csv", config);
```

The default sequence rotates the pen about world Z at the central home pose, writes on the +X wall, returns home, then rotates toward the +Y wall and writes again. The first wall's ink stays visible. Set `config.writingYaws` to any selection of `0, 90, 180, -90` for +X, +Y, -X, and -Y. Set `config.renderVideo = false` to generate motion data without encoding a video.

Edit `simulationConfig.m` for robot dimensions, pen offset, initial yaw, wall search candidates, joint speed and acceleration limits, video settings, and output paths. Outputs go to `output/wall_writing.mp4`, `output/joint_angles.csv`, `output/joint_diagnostics.csv`, and `output/wrist_motion.png`.

## Generate position data

```matlab
config = simulationConfig();
generatePathCsv("data/ucla_positions.csv", config);
```

The generator writes the full acceleration-limited UCLA path. The supplied position CSV retains the original 1,939 moving samples. Repeated stationary configurations keep their first and last timestamp. All moving samples and the elapsed time of stationary holds are preserved.

A custom CSV must contain `x_mm, y_mm, z_mm` and a nonzero drawing stroke. These are paper coordinates, with X across the page, Y up, and Z away from the paper. Optional columns are `time_s, penDown, contourId`. Timestamps must increase. The simulator rotates and places the paper coordinates onto the selected flat wall, scales XY to fit the reachable area, and keeps lift distance in millimeters. The pen has a fixed downward mounting offset and points horizontally toward the wall.

Imported paths use the Cartesian acceleration planner. The planner retains timed holds and uses each input move block's original duration as a lower bound. Individual waypoint times can shift. A joint retiming pass can lengthen the writing duration further. Disable these with `profileCsvMotion` and `autoSlowWritingForJoints` in the configuration when inspecting the original timing.

## Code layout

| Location | Responsibility |
|---|---|
| `simulateWriting.m` | Sequence the walls and export the video and motion data |
| `simulationConfig.m` | Editable dimensions, motion limits, camera, and filenames |
| `generatePathCsv.m` | Generate the full position CSV |
| `+delta/+motion/` | Wall placement, acceleration profiles, and motion timing |
| `+delta/+kinematics/` | Forward and inverse kinematics and coordinate transforms |
| `+delta/+graphics/` | Scene creation, motor frames, and link graphics |
| `+delta/+io/` | CSV parsing and stationary hold endpoints |
| `+delta/runWall.m` | Sample one wall pass and record CSV configurations during generation |
| `data/` | Position inputs |
| `reference/` | Provided notes and sample outputs |

The motion generator records stationary run endpoints as it samples the motion. Video frames and diagnostic derivatives are evaluated at the video frame rate. CSVs use nonuniform timestamps because stationary runs need only two rows. The configured limits are simulation values, and the stick model does not validate the physical bracket or contact forces.
