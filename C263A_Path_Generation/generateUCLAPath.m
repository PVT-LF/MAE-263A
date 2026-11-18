
function traj = generateUCLAPath(p)
% GENERATEUCLAPATH
% UCLA hollow bold letter writing trajectory.
% Output: time, x, y, z, penDown, contourId.
% Units: mm, seconds.
%
% This is a Cartesian path generator.
% No robot inverse kinematics are included.

if nargin < 1
    p = struct();
end

%% 1. Read input parameters
W = getParam(p,'width',60);
H = getParam(p,'height',90);
T = getParam(p,'thickness',12);
gap = getParam(p,'gap',20);

step = getParam(p,'spacing',Inf); % Inf stores one keyframe per segment.
lift = getParam(p,'penLift',5);
vDraw = getParam(p,'drawSpeed',20);
vTravel = getParam(p,'travelSpeed',40);
vLift = getParam(p,'liftSpeed',10);


%% Validate all input parameters
values = {W, H, T, gap, lift, ...
          vDraw, vTravel, vLift};

names = {'width', 'height', 'thickness', 'gap', ...
         'penLift', 'drawSpeed', ...
         'travelSpeed', 'liftSpeed'};

for k = 1:numel(values)
    value = values{k};

    assert(isnumeric(value) && isreal(value) && ...
           isscalar(value) && isfinite(value) && ...
           value > 0, ...
           '%s must be a finite positive scalar.', ...
           names{k});
end

assert(isnumeric(step) && isreal(step) && isscalar(step) && step > 0, ...
    'spacing must be positive or Inf for compact keyframes.');

% Geometric constraints for the current letter U
assert(H >= W/2, ...
    'Height must be at least half of width.');

assert(T < min(W/2,H/2), ...
    'Stroke thickness is too large.');


%% 2. Generate letter outlines
paths = cell(5,1);

% --- U: outer and inner rounded boundaries ---
R = W/2;

aOuter = linspace(pi,2*pi,120)';
aInner = linspace(0,-pi,120)';

outerU = [R+R*cos(aOuter), R+R*sin(aOuter)];
innerU = [R+(R-T)*cos(aInner), ...
          R+(R-T)*sin(aInner)];

paths{1} = [
    0 H;
    0 R;
    outerU;
    W H;
    W-T H;
    W-T R;
    innerU;
    T H;
    0 H
];

% --- C: outer and inner elliptical boundaries ---
x0 = W + gap;
cx = x0 + W/2;
cy = H/2;

a = linspace(pi/4,7*pi/4,220)';

outerC = [cx+(W/2)*cos(a), ...
          cy+(H/2)*sin(a)];

innerC = [cx+(W/2-T)*cos(flipud(a)), ...
          cy+(H/2-T)*sin(flipud(a))];

paths{2} = [outerC; innerC; outerC(1,:)];

% --- L: block letter outline ---
x0 = 2*(W+gap);

paths{3} = [
    x0     0;
    x0     H;
    x0+T   H;
    x0+T   T;
    x0+W   T;
    x0+W   0;
    x0     0
];


% --- A: outer and inner contours ---
% All slanted sides use the same slope.
% Stroke thickness is controlled by T.

x0 = 3*(W+gap);

% 1. Outer side geometry
xTopLeft = 22*W/60;
xTopRight = W-xTopLeft;

% dx/dy of the outer slanted sides
s = xTopLeft/H;

% 2. Perpendicular offset for thickness T
offset = T*sqrt(1+s^2);

% 3. Horizontal crossbar geometry
yBarBottom = 23*H/90;
yHoleBottom = yBarBottom+T;

% 4. Inner slanted boundaries of the legs
xLegBottom = offset;
xLegAtBar = offset+s*yBarBottom;

% 5. Inner triangular hole
yHoleTop = (W/2-offset)/s;


% Check the top clearance of the inner triangular hole
topClearance = H - yHoleTop;
minClearance = 0.6*T;

assert(topClearance >= minClearance, ...
    'A letter error: Top clearance is less than 0.6 times the stroke thickness.');

assert(yHoleTop > yHoleBottom, ...
    'Thickness is too large for the A hole.');

assert(xLegAtBar < W/2, ...
    'Thickness is too large for the A legs.');

xHoleLeft = offset+s*yHoleBottom;
xHoleRight = W-xHoleLeft;

% 6. A outer contour (including lower legs)
paths{4} = [
    x0,                 0;
    x0+xTopLeft,        H;
    x0+xTopRight,       H;
    x0+W,               0;
    x0+W-xLegBottom,    0;
    x0+W-xLegAtBar,     yBarBottom;
    x0+xLegAtBar,       yBarBottom;
    x0+xLegBottom,      0;
    x0,                 0
];

% 7. A inner triangular hole
paths{5} = [
    x0+W/2,            yHoleTop;
    x0+xHoleLeft,      yHoleBottom;
    x0+xHoleRight,     yHoleBottom;
    x0+W/2,            yHoleTop
];



%% 3. Build a continuous 3D trajectory
% Data columns:
% [time, x, y, z, penDown, contourId]

first = paths{1}(1,:);

% Start above the paper
rows = [0, first(1), first(2), lift, 0, 0];

for i = 1:numel(paths)

    P = paths{i};
    startXY = P(1,:);
    endXY = P(end,:);

    % A. Travel to the next contour above the paper
    rows = appendMove(rows, ...
        [startXY lift],vTravel,step,0,i);

    % B. Lower the pen to the paper
    rows = appendMove(rows, ...
        [startXY 0],vLift,step,0,i);

    % The pen touches the paper
    rows(end,5) = 1;

    % C. Draw the contour
    for j = 2:size(P,1)
        rows = appendMove(rows, ...
            [P(j,:) 0],vDraw,step,1,i);
    end

    % D. Lift the pen after drawing
    rows = appendMove(rows, ...
        [endXY lift],vLift,step,0,i);

end

%% 4. Return a table
traj = array2table(rows, ...
    'VariableNames', { ...
    'time_s', ...
    'x_mm', ...
    'y_mm', ...
    'z_mm', ...
    'penDown', ...
    'contourId'});

end

%% Helper: use user parameter or default value
function value = getParam(p,name,defaultValue)
    if isfield(p,name)
        value = p.(name);
    else
        value = defaultValue;
    end
end

%% Helper: interpolate a 3D motion segment
function rows = appendMove(rows,target,speed,step,penDown,id)

start = rows(end,2:4);
delta = target-start;
distance = norm(delta);

% Ignore zero-length movements
if distance < 1e-9
    return;
end

% Straight segments are represented by endpoints unless dense output is requested.
n = max(1,ceil(distance/step));
alpha = (1:n).' / n;
xyz = start + alpha*delta;
xyz(end,:) = target;
time = rows(end,1) + alpha*(distance/speed);
rows = [rows; time, xyz, repmat([penDown,id],n,1)];
end
