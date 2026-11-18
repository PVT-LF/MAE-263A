% ============================================================
% HELPER 3: MULTI-SEGMENT PATH WITH VELOCITY LOOK-AHEAD
% ============================================================

function rows = appendProfiledPolyline( ...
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
