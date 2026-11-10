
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

step = getParam(p,'spacing',1);
lift = getParam(p,'penLift',5);

vDraw = getParam(p,'drawSpeed',20);
vTravel = getParam(p,'travelSpeed',40);
vLift = getParam(p,'liftSpeed',10);


%% Validate all input parameters
values = {W, H, T, gap, step, lift, ...
          vDraw, vTravel, vLift};

names = {'width', 'height', 'thickness', 'gap', ...
         'spacing', 'penLift', 'drawSpeed', ...
         'travelSpeed', 'liftSpeed'};

for k = 1:numel(values)
    value = values{k};

    assert(isnumeric(value) && isreal(value) && ...
           isscalar(value) && isfinite(value) && ...
           value > 0, ...
           '%s must be a finite positive scalar.', ...
           names{k});
end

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

% --- A: outer contour ---
x0 = 3*(W+gap);

ax = [0;22;38;60;47;42;18;13;0]*W/60;
ay = [0;90;90;0;0;23;23;0;0]*H/90;

paths{4} = [x0+ax, ay];

% --- A: inner triangular hole ---
% Make the inner sides parallel to the outer sides

yTop = 70*H/90;
yBottom = 38*H/90;

% Outer side: change in x divided by change in y
slopeXY = (22*W/60)/H;

% Horizontal offset from the center to each bottom corner
halfBase = slopeXY*(yTop-yBottom);

xCenter = W/2;

paths{5} = [
    x0+xCenter,           yTop;
    x0+xCenter-halfBase,  yBottom;
    x0+xCenter+halfBase,  yBottom;
    x0+xCenter,           yTop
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

% Divide the movement into small segments
n = max(1,ceil(distance/step));
t0 = rows(end,1);

for k = 1:n
    alpha = k/n;

    xyz = start + alpha*delta;
    time = t0 + alpha*distance/speed;

    rows(end+1,:) = [time,xyz,penDown,id];
end

end
