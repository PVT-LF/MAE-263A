
function traj = generateUCLAPath(p)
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

    rows = appendPolyline( ...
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

rows = appendPolyline( ...
    rows,P,vMax,aMax,aCurve, ...
    step,sampleTime, ...
    cornerAngleDeg,penDown,id);

end


% ============================================================
% HELPER 3: MULTI-SEGMENT PATH WITH VELOCITY LOOK-AHEAD
% ============================================================

function rows = appendPolyline( ...
    rows,P,vMax,aMax,aCurve, ...
    step,sampleTime,cornerAngleDeg,penDown,id)

% Resample the geometric polyline.
% All distances are already in physical mm.

Q = resamplePolyline(P,step);

M = size(Q,1);

if M < 2
    return;
end

% Segment lengths
dQ = diff(Q,1,1);
ds = sqrt(sum(dQ.^2,2));

% Upper speed limit at every path point
vLimit = vMax*ones(M,1);

% Exact stop at the beginning and end
vLimit(1) = 0;
vLimit(end) = 0;

%% A. CORNER AND CURVATURE SPEED LIMITS

for i = 2:M-1

    d1 = Q(i,:)-Q(i-1,:);
    d2 = Q(i+1,:)-Q(i,:);

    L1 = norm(d1);
    L2 = norm(d2);

    if L1<1e-12 || L2<1e-12
        vLimit(i) = 0;
        continue;
    end

    t1 = d1/L1;
    t2 = d2/L2;

    c = dot(t1,t2);
    c = max(-1,min(1,c));

    turnAngle = acosd(c);

    if turnAngle >= cornerAngleDeg

        % Sharp corner:
        % reduce speed to zero before changing direction.
        vLimit(i) = 0;

    elseif turnAngle > 1e-6

        % Approximate local curvature:
        % kappa = 2 sin(turnAngle/2) / average step

        averageStep = (L1+L2)/2;

        kappa = 2*sind(turnAngle/2)/averageStep;

        % Normal acceleration a = v^2*kappa
        vCurve = sqrt(aCurve/kappa);

        vLimit(i) = min(vLimit(i),vCurve);
    end
end

%% B. FORWARD PASS: ACCELERATION CONSTRAINT

v = vLimit;

for i = 2:M

    reachableSpeed = sqrt( ...
        v(i-1)^2+2*aMax*ds(i-1));

    v(i) = min(v(i),reachableSpeed);
end

%% C. BACKWARD PASS: DECELERATION CONSTRAINT

for i = M-1:-1:1

    reachableSpeed = sqrt( ...
        v(i+1)^2+2*aMax*ds(i));

    v(i) = min(v(i),reachableSpeed);
end

%% D. GENERATE PHYSICALLY TIMED SAMPLES

for i = 1:M-1

    A = Q(i,:);
    B = Q(i+1,:);

    L = ds(i);

    v0 = v(i);
    v1 = v(i+1);

    % Compute a trapezoidal or triangular profile
    profile = makeVelocityProfile( ...
        L,v0,v1,vMax,aMax);

    Tseg = profile.totalTime;

    % Limit the temporal and spatial sampling intervals
    n = max([ ...
        1, ...
        ceil(Tseg/sampleTime), ...
        ceil(profile.vPeak*Tseg/step)]);

    tStart = rows(end,1);

    for k = 1:n

        tLocal = (k/n)*Tseg;

        % Arc length traversed at tLocal
        sLocal = profileDistance(profile,tLocal);

        fraction = sLocal/L;

        xyz = A+fraction*(B-A);

        % Force exact endpoint on last sample
        if k == n
            xyz = B;
            tLocal = Tseg;
        end

        rows(end+1,:) = [ ...
            tStart+tLocal, ...
            xyz,penDown,id];
    end
end

end


% ============================================================
% HELPER 4: RESAMPLE POLYLINE
%
% Preserve original contour corners.
% Remove duplicate consecutive points.
% ============================================================

function Q = resamplePolyline(P,step)

Q = P(1,:);

for i = 1:size(P,1)-1

    A = P(i,:);
    B = P(i+1,:);

    L = norm(B-A);

    if L<1e-10
        continue;
    end

    n = max(1,ceil(L/step));

    for j = 1:n

        alpha = j/n;

        Q(end+1,:) = A+alpha*(B-A);
    end
end

end


% ============================================================
% HELPER 5: TRAPEZOIDAL / TRIANGULAR SPEED PROFILE
%
% Known:
%   distance L
%   initial speed v0
%   final speed v1
%   maximum speed vMax
%   acceleration limit aMax
% ============================================================

function profile = makeVelocityProfile( ...
    L,v0,v1,vMax,aMax)

assert(L>0,'Segment length must be positive.');

% Distance needed to accelerate to vMax
dAcc = max(0,(vMax^2-v0^2)/(2*aMax));

% Distance needed to decelerate from vMax
dDec = max(0,(vMax^2-v1^2)/(2*aMax));

if dAcc+dDec <= L

    % TRAPEZOIDAL PROFILE
    vPeak = vMax;

    tAcc = (vPeak-v0)/aMax;
    tDec = (vPeak-v1)/aMax;

    dCruise = L-dAcc-dDec;
    tCruise = dCruise/vPeak;

else

    % TRIANGULAR PROFILE
    % No constant-speed phase

    vPeak = sqrt( ...
        aMax*L+(v0^2+v1^2)/2);

    tAcc = (vPeak-v0)/aMax;
    tDec = (vPeak-v1)/aMax;

    dCruise = 0;
    tCruise = 0;
end

profile.L = L;
profile.v0 = v0;
profile.v1 = v1;
profile.a = aMax;
profile.vPeak = vPeak;

profile.tAcc = tAcc;
profile.tCruise = tCruise;
profile.tDec = tDec;

profile.dAcc = ...
    v0*tAcc+0.5*aMax*tAcc^2;

profile.dCruise = dCruise;

profile.totalTime = ...
    tAcc+tCruise+tDec;

end


% ============================================================
% HELPER 6: DISTANCE AS A FUNCTION OF TIME
%
% This preserves acceleration/deceleration within
% each segment rather than using constant-speed
% linear interpolation.
% ============================================================

function s = profileDistance(profile,t)

a = profile.a;

v0 = profile.v0;
vPeak = profile.vPeak;

tAcc = profile.tAcc;
tCruise = profile.tCruise;
tTotal = profile.totalTime;

if t <= tAcc

    % Acceleration phase
    s = v0*t+0.5*a*t^2;

elseif t <= tAcc+tCruise

    % Constant-speed phase
    tc = t-tAcc;

    s = profile.dAcc+vPeak*tc;

else

    % Deceleration phase
    td = t-tAcc-tCruise;

    s = profile.dAcc+profile.dCruise+ ...
        vPeak*td-0.5*a*td^2;
end

% Protect against tiny floating-point errors
s = max(0,min(profile.L,s));

% Ensure exact final endpoint
if abs(t-tTotal)<1e-10
    s = profile.L;
end

end
