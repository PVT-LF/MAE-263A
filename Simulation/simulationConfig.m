function config = simulationConfig()
% Edit these values to match the robot and desired output.

% Robot dimensions (mm). Radii are measured to the arm attachments.
config.upperPlatformRadius = 65;
config.lowerPlatformRadius = 45;
config.upper = 100;
config.lower = 200;
config.rodSpacing = 14;
config.penLength = 65;
config.pivotDrop = 20;

% Joint constraints and home pose (degrees).
config.angleLimit = 85;
config.homeQ = [30 30 30];
% World-Z pen heading at the shared home pose. If this matches the first
% selected wall, start opposite that wall to demonstrate the wrist rotation.
config.initialYaw = 180;
config.homeYawOffset = 180; % From the selected wall heading to the home orientation.
% Select 1–4 distinct walls, in the order the robot should visit them.
% 0 = +X, 90 = +Y, 180 = -X, -90 = -Y, in world coordinates.
% Examples: [0 180] visits opposite walls; [0 90 180 -90] visits all four.
% Repeated headings and headings outside this list are rejected.
config.writingYaws = [0 90];
config.writingYaw = 0; % 0 toward +X, 90 toward +Y, 180 toward -X, -90 toward -Y.
config.qMaxSpeed = [45 45 45];
config.qMaxAccel = [90 90 90];
config.m4MaxSpeed = 90;
config.m4MaxAccel = 180;
config.autoSlowWritingForJoints = true;
config.profileCsvMotion = true; % Apply the acceleration planner to imported paths.

% Writing area candidates, relative to the selected wall heading.
config.scales = 0.70:-0.05:0.15;
config.wallChoices = [85 95 105 75];
config.heightChoices = [-290 -300 -280 -310 -270];
config.approachMaxSpeed = 15;
config.approachMaxAccel = 80;
config.retractDistance = 8;
config.wallMargin = 22;

% Animation settings and output names.
root = fileparts(mfilename('fullpath'));
outputFolder = fullfile(root,'output');
config.circleResolution = 121;
config.motorFrameLength = 19; % Length of the frame axes drawn in the video (mm).
config.upperDiskAlpha = 0.18;
config.lowerDiskAlpha = 0.25;
config.fps = 30;
config.figurePosition = [80 80 1000 680]; % Render window in screen pixels.
config.titleFontSize = 42;
config.coordinateFontSize = 13;
config.readoutFontSize = 20;
config.motorLabelFontSize = 12;
config.cameraYaw = -45; % Fixed view throughout the two-wall sequence.
config.renderVideo = true; % Set false to check the motion and export joint CSVs only.
config.homeHoldTime = 1;
config.finalHoldTime = 2;
config.videoName = fullfile(outputFolder,'wall_writing.mp4');
config.angleCsvName = fullfile(outputFolder,'joint_angles.csv');
config.diagCsvName = fullfile(outputFolder,'joint_diagnostics.csv');
config.m4PlotName = fullfile(outputFolder,'wrist_motion.png');

% Built-in writing path. Use up to 5 letters, digits, or spaces.
% One string repeats on all selected walls. A string array assigns one
% word per wall in writingYaws order, for example ["HELLO" "WORLD"].
% Each word allows 1–5 letters, digits, or spaces. CSV input takes precedence.
config.writingText = "UCLA";
config.customWritingScale = 0.35; % Fixed wall scale for custom lettering.

% Built-in trajectory planner.
% Letter geometry
config.p.width = 60;
config.p.height = 70;
config.p.thickness = 12;
config.p.gap = 30;

% Spatial and temporal sampling
config.p.spacing = 1;
config.p.sampleTime = 0.02;
config.p.penLift = 10;

% Cartesian velocities (mm/s)
config.p.drawSpeed = 20;
config.p.travelSpeed = 40;
config.p.liftSpeed = 10;

% Cartesian accelerations (mm/s^2)
config.p.drawAccel = 100;
config.p.travelAccel = 150;
config.p.liftAccel = 80;
config.p.curveAccel = 100;

% Stop at sufficiently sharp letter corners
config.p.cornerAngleDeg = 20;
end
