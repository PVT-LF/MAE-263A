
function traj = generateUclaPath(p)
% ============================================================
% GENERATEUCLAPATH - ACCELERATION-LIMITED VERSION
%
% UCLA hollow bold outline writing path.
%
% Motion planning:
%   - Trapezoidal / triangular velocity profiles
%   - Forward-backward velocity look-ahead
%   - Exact stop at sharp corners
%   - Curvature-based speed limit for smooth curves
%   - Acceleration and deceleration for pen lift/travel
%
% IMPORTANT:
%   Geometry is scaled BEFORE velocity planning.
%   Speed and acceleration values remain physical units.
%
% Output:
%   time_s, x_mm, y_mm, z_mm, penDown, contourId
%
% Units:
%   mm, seconds, mm/s, mm/s^2
%
% No Robotics Toolbox required.
% ============================================================

if nargin < 1
    p = struct();
end

%% 1. READ GEOMETRY PARAMETERS

W = getParam(p,'width',60);
H = getParam(p,'height',90);
T = getParam(p,'thickness',12);
gap = getParam(p,'gap',20);

% Physical drawing size multiplier
scale = getParam(p,'scale',1);

% Maximum spatial interval and time interval
step = getParam(p,'spacing',1);
sampleTime = getParam(p,'sampleTime',0.02);

% Pen lift height - remains in physical millimeters
lift = getParam(p,'penLift',5);

%% 2. READ MOTION PARAMETERS

% Maximum velocities (mm/s)
vDraw = getParam(p,'drawSpeed',20);
vTravel = getParam(p,'travelSpeed',40);
vLift = getParam(p,'liftSpeed',10);

% Tangential acceleration limits (mm/s^2)
aDraw = getParam(p,'drawAccel',100);
aTravel = getParam(p,'travelAccel',150);
aLift = getParam(p,'liftAccel',80);

% Normal acceleration limit for curved contours
aCurve = getParam(p,'curveAccel',100);

% If the direction change exceeds this angle,
% the pen will stop at the corner.
cornerAngleDeg = getParam(p,'cornerAngleDeg',20);

%% 3. VALIDATE INPUTS

values = { ...
    W,H,T,gap,scale,step,sampleTime,lift, ...
    vDraw,vTravel,vLift, ...
    aDraw,aTravel,aLift,aCurve};

names = { ...
    'width','height','thickness','gap', ...
    'scale','spacing','sampleTime','penLift', ...
    'drawSpeed','travelSpeed','liftSpeed', ...
    'drawAccel','travelAccel','liftAccel', ...
    'curveAccel'};

for k = 1:numel(values)

    value = values{k};

    assert(isnumeric(value) && ...
           isreal(value) && ...
           isscalar(value) && ...
           isfinite(value) && ...
           value > 0, ...
           '%s must be a finite positive scalar.', ...
           names{k});
end

assert(isnumeric(cornerAngleDeg) && ...
       isreal(cornerAngleDeg) && ...
       isscalar(cornerAngleDeg) && ...
       isfinite(cornerAngleDeg) && ...
       cornerAngleDeg > 0 && ...
       cornerAngleDeg < 180, ...
       'cornerAngleDeg must be between 0 and 180.');

% Original geometry constraints
assert(H >= W/2, ...
    'Height must be at least half of width.');

assert(T < min(W/2,H/2), ...
    'Stroke thickness is too large.');

%% 4. GENERATE ORIGINAL LETTER OUTLINES

paths = cell(5,1);

% ------------------------------------------------------------
% U: outer and inner rounded boundaries
% ------------------------------------------------------------

R = W/2;

aOuter = linspace(pi,2*pi,120)';
aInner = linspace(0,-pi,120)';

outerU = [ ...
    R+R*cos(aOuter), ...
    R+R*sin(aOuter)];

innerU = [ ...
    R+(R-T)*cos(aInner), ...
    R+(R-T)*sin(aInner)];

paths{1} = [
    0,   H;
    0,   R;
    outerU;
    W,   H;
    W-T, H;
    W-T, R;
    innerU;
    T,   H;
    0,   H
];

% ------------------------------------------------------------
% C: outer and inner elliptical boundaries
% ------------------------------------------------------------

x0 = W+gap;

cx = x0+W/2;
cy = H/2;

a = linspace(pi/4,7*pi/4,220)';

outerC = [ ...
    cx+(W/2)*cos(a), ...
    cy+(H/2)*sin(a)];

innerC = [ ...
    cx+(W/2-T)*cos(flipud(a)), ...
    cy+(H/2-T)*sin(flipud(a))];

paths{2} = [ ...
    outerC;
    innerC;
    outerC(1,:)
];

% ------------------------------------------------------------
% L: block letter outline
% ------------------------------------------------------------

x0 = 2*(W+gap);

paths{3} = [
    x0,     0;
    x0,     H;
    x0+T,   H;
    x0+T,   T;
    x0+W,   T;
    x0+W,   0;
    x0,     0
];

% ------------------------------------------------------------
% A: outer and inner contours
% Original thickness and clearance rules preserved
% ------------------------------------------------------------

x0 = 3*(W+gap);

xTopLeft = 22*W/60;
xTopRight = W-xTopLeft;

s = xTopLeft/H;

offset = T*sqrt(1+s^2);

yBarBottom = 23*H/90;
yHoleBottom = yBarBottom+T;

xLegBottom = offset;
xLegAtBar = offset+s*yBarBottom;

yHoleTop = (W/2-offset)/s;

topClearance = H-yHoleTop;
minClearance = 0.6*T;

assert(topClearance >= minClearance, ...
    ['A letter error: Top clearance is ', ...
     'less than 0.6 times stroke thickness.']);

assert(yHoleTop > yHoleBottom, ...
    'Thickness is too large for the A hole.');

assert(xLegAtBar < W/2, ...
    'Thickness is too large for A legs.');

xHoleLeft = offset+s*yHoleBottom;
xHoleRight = W-xHoleLeft;

% Outer contour
paths{4} = [
    x0,                  0;
    x0+xTopLeft,         H;
    x0+xTopRight,        H;
    x0+W,                0;
    x0+W-xLegBottom,     0;
    x0+W-xLegAtBar,      yBarBottom;
    x0+xLegAtBar,        yBarBottom;
    x0+xLegBottom,       0;
    x0,                  0
];

% Inner triangular hole
paths{5} = [
    x0+W/2,             yHoleTop;
    x0+xHoleLeft,       yHoleBottom;
    x0+xHoleRight,      yHoleBottom;
    x0+W/2,             yHoleTop
];

%% 5. SCALE GEOMETRY BEFORE TRAJECTORY PLANNING

% Only XY geometry is scaled.
% Pen lift, velocities and accelerations
% remain in actual physical units.

for i = 1:numel(paths)
    paths{i} = paths{i}*scale;
end

%% 6. BUILD ACCELERATION-LIMITED 3D TRAJECTORY

% Internal row format:
% [time_s x_mm y_mm z_mm penDown contourId]

firstXY = paths{1}(1,:);

% Begin with pen lifted
rows = [ ...
    0,firstXY(1),firstXY(2),lift,0,0];

for i = 1:numel(paths)

    P = paths{i};

    startXY = P(1,:);
    endXY = P(end,:);

    % --------------------------------------------------------
    % A. Travel to the next contour with pen lifted
    % --------------------------------------------------------

    target = [startXY,lift];

    rows = appendMotion( ...
        rows,target, ...
        vTravel,aTravel,aCurve, ...
        step,sampleTime, ...
        cornerAngleDeg,0,i);

    % --------------------------------------------------------
    % B. Lower pen with acceleration and deceleration
    % --------------------------------------------------------

    target = [startXY,0];

    rows = appendMotion( ...
        rows,target, ...
        vLift,aLift,aCurve, ...
        step,sampleTime, ...
        cornerAngleDeg,0,i);

    % Pen touches surface at the current point
    rows(end,5) = 1;

    % --------------------------------------------------------
    % C. Draw the entire contour using look-ahead planning
    %
    % IMPORTANT:
    % Do not stop at every 1 mm sampled point.
    % Only stop at real sharp corners.
    % --------------------------------------------------------

    P3 = [P,zeros(size(P,1),1)];

    rows = delta.motion.appendSpeedProfile( ...
        rows,P3, ...
        vDraw,aDraw,aCurve, ...
        step,sampleTime, ...
        cornerAngleDeg,1,i);

    % --------------------------------------------------------
    % D. Lift pen after finishing the contour
    % --------------------------------------------------------

    target = [endXY,lift];

    rows = appendMotion( ...
        rows,target, ...
        vLift,aLift,aCurve, ...
        step,sampleTime, ...
        cornerAngleDeg,0,i);

end

%% 7. RETURN TABLE

traj = array2table(rows, ...
    'VariableNames',{ ...
    'time_s', ...
    'x_mm', ...
    'y_mm', ...
    'z_mm', ...
    'penDown', ...
    'contourId'});

%% 8. FINAL VALIDATION

dt = diff(traj.time_s);

xyz = [ ...
    traj.x_mm, ...
    traj.y_mm, ...
    traj.z_mm];

ds = sqrt(sum(diff(xyz,1,1).^2,2));

assert(all(isfinite(rows(:))), ...
    'Trajectory contains invalid values.');

assert(all(dt > 0), ...
    'Time must be strictly increasing.');

assert(all(ds <= step+1e-6), ...
    'Some spatial steps exceed the limit.');

assert(any(traj.penDown==1) && ...
       any(traj.penDown==0), ...
       'Both pen-up and pen-down points are required.');

end


% ============================================================
% HELPER 1: READ PARAMETER
% ============================================================

function value = getParam(p,name,defaultValue)

if isfield(p,name)
    value = p.(name);
else
    value = defaultValue;
end

end


% ============================================================
% HELPER 2: SINGLE STRAIGHT MOTION
%
% Every standalone travel/lift movement starts and
% ends at zero velocity.
% ============================================================

function rows = appendMotion( ...
    rows,target,vMax,aMax,aCurve, ...
    step,sampleTime,cornerAngleDeg,penDown,id)

start = rows(end,2:4);

if norm(target-start)<1e-10
    return;
end

P = [start;target];

rows = delta.motion.appendSpeedProfile( ...
    rows,P,vMax,aMax,aCurve, ...
    step,sampleTime, ...
    cornerAngleDeg,penDown,id);

end
