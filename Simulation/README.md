# Delta wall-writing simulation

Set MATLAB's current folder to `Simulation`. The three public commands are `simulationConfig`, `generatePathCsv`, and `simulateWriting`.

```matlab
config = simulationConfig();
simulateWriting("data/ucla_positions.csv", config);
```

The default sequence rotates the pen about world Z at the central home pose, writes on the +X wall, returns home, then rotates toward the +Y wall and writes again. The first wall's ink stays visible. Set `config.writingYaws` to any selection of `0, 90, 180, -90` for +X, +Y, -X, and -Y. Set `config.renderVideo = false` to generate motion data without encoding a video.

Edit `simulationConfig.m` for robot dimensions, pen offset, initial yaw, wall search candidates, joint speed and acceleration limits, video settings, and output paths. Outputs go to `output/wall_writing.mp4`, `output/joint_angles.csv`, `output/joint_diagnostics.csv`, and `output/wrist_motion.png`.

## Choose the writing text

Set `config.writingText` in `simulationConfig.m` or override it before running:

```matlab
config = simulationConfig();
config.writingYaws = [0 90];
config.writingText = ["HELLO" "WORLD"];
simulateWriting("", config);
generatePathCsv("output/hello_positions.csv", config, 1);
generatePathCsv("output/world_positions.csv", config, 2);
```

Use one string to repeat on every selected wall, or one string per wall in visit order. The optional third argument to `generatePathCsv` selects a wall by its position in `writingYaws` and defaults to the first wall. Use 1–5 letters, digits, or spaces, counting spaces between words. Lowercase is drawn as uppercase. Custom text uses hollow outlines. Rounded parts are defined by arcs and cubic Bézier curves, then sampled into pen positions. Adjust `config.p.thickness` to change the outline width. The default `UCLA` keeps its original hollow outlines. All 26 letters have their own stroke definitions. Adding characters preserves their size and spacing. Custom text uses the fixed `config.customWritingScale` on the wall, so the planner checks reach without automatically reducing the letter size.

An explicit input CSV takes precedence over the configured text. The supplied UCLA CSV retains its original 1,939 samples. Generated paths retain moving samples and the endpoints of stationary holds.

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

The motion generator records stationary run endpoints as it samples the motion. Video frames and diagnostic derivatives are evaluated at the video frame rate. CSVs use nonuniform timestamps because stationary runs need only two rows. The configured limits are simulation values, and the stick model does not validate the physical bracket or contact forces.

If the configured initial heading matches the first wall, the simulator starts with the pen facing the opposite direction to show the initial wrist rotation. Later walls can match the shared home heading and use a zero-duration wrist turn.
