function plan = planWall(csvFile,config)
% Choose a reachable wall placement and plan all motion phases.
%% 1. DELTA GEOMETRY - UPDATE AFTER CAD IS FINALIZED

% ------------------------------------------------------------
% CIRCULAR PLATFORMS
% ------------------------------------------------------------

upperPlatformRadius = config.upperPlatformRadius;
lowerPlatformRadius = config.lowerPlatformRadius;

% Three arm attachment points are placed on each circle
% at 120-degree intervals.
%
% Zain's FK/IK functions use equivalent equilateral
% triangle SIDE LENGTHS.
%
% For a triangle whose SIDE MIDPOINTS lie on the circle:
%
% sideLength = 2*sqrt(3)*radius
%
% These conversions are INTERNAL ONLY.
% Users should edit the radii above, not e or m.

m = 2*sqrt(3)*upperPlatformRadius;
e = 2*sqrt(3)*lowerPlatformRadius;

% Equivalent attachment-point radii
rBase = upperPlatformRadius;
rEnd = lowerPlatformRadius;

% ------------------------------------------------------------
% DELTA ARMS
% ------------------------------------------------------------

upper = config.upper;
lower = config.lower;

rodSpacing = config.rodSpacing;

% ------------------------------------------------------------
% END EFFECTOR AND PEN
% ------------------------------------------------------------

penLength = config.penLength;
pivotDrop = config.pivotDrop;

% ------------------------------------------------------------
% JOINT CONSTRAINTS AND VISUALIZATION
% ------------------------------------------------------------

angleLimit = config.angleLimit;
motorAngles = [0 120 -120];

% Number of samples used to draw each circular disk
circleResolution = config.circleResolution;

% Circle surface transparency
upperDiskAlpha = config.upperDiskAlpha;
lowerDiskAlpha = config.lowerDiskAlpha;

assert(upperPlatformRadius > 0 && ...
       lowerPlatformRadius > 0 && ...
       upper > 0 && lower > 0 && ...
       penLength > 0 && pivotDrop >= 0, ...
       'Robot geometric dimensions must be valid.');

fprintf('\n=== CIRCULAR PLATFORM GEOMETRY ===\n');
fprintf('Upper platform radius: %.2f mm\n', ...
    upperPlatformRadius);
fprintf('Lower platform radius: %.2f mm\n', ...
    lowerPlatformRadius);
fprintf('Equivalent FK/IK m: %.3f mm\n',m);
fprintf('Equivalent FK/IK e: %.3f mm\n',e);
fprintf('Upper arm length: %.2f mm\n',upper);
fprintf('Lower arm length: %.2f mm\n',lower);
fprintf('Pen length: %.2f mm\n',penLength);
fprintf('Vertical pen offset: %.2f mm\n',pivotDrop);

%% 2. INITIAL HOME CONFIGURATION

homeQ = config.homeQ;

writingYaw = config.writingYaw;
assert(ismember(writingYaw,[0 90 180 -90]),'Use a wall yaw of 0, 90, 180, or -90 degrees.');
validateattributes(config.homeYawOffset,{'numeric'},{'scalar','real','finite'});
homeYaw = writingYaw + config.homeYawOffset;
if isfield(config,'initialYaw')
    homeYaw = config.initialYaw;
end
if homeYaw < -180 || homeYaw > 180
    homeYaw = mod(homeYaw + 180,360) - 180;
end
yawDirection = sign(writingYaw-homeYaw);
wallNormal = [cosd(writingYaw) sind(writingYaw) 0];
paperRight = [wallNormal(2) -wallNormal(1) 0];
up = [0 0 1];
penOffset = penLength*wallNormal - pivotDrop*up;

[homeX,homeY,homeZ] = delta.kinematics.forward( ...
    homeQ(1),homeQ(2),homeQ(3), ...
    e,m,lower,upper);

homeCenter = [homeX homeY homeZ];

assert(isreal(homeCenter) && ...
       all(isfinite(homeCenter)), ...
       'Invalid Home configuration.');

assert(norm(homeCenter(1:2)) < 1e-4, ...
       'Home must be centered on the world Z axis.');

assert(all(abs(homeQ)<=angleLimit), ...
       'Home angles exceed the specified limit.');

fprintf('\n=== HOME POSITION ===\n');
fprintf('M1 = %.2f deg\n',homeQ(1));
fprintf('M2 = %.2f deg\n',homeQ(2));
fprintf('M3 = %.2f deg\n',homeQ(3));
fprintf('M4 = %.2f deg\n',homeYaw);
fprintf('Platform center: (%.3f, %.3f, %.3f) mm\n', ...
    homeCenter);

%% 3. ACCELERATION-LIMITED WRITING SETTINGS

p = config.p;

% Provisional joint constraints
qMaxSpeed = config.qMaxSpeed;
qMaxAccel = config.qMaxAccel;

% M4 angular motion limits
m4MaxSpeed = config.m4MaxSpeed;
m4MaxAccel = config.m4MaxAccel;

% Pen approach and retraction
approachMaxSpeed = config.approachMaxSpeed;
approachMaxAccel = config.approachMaxAccel;
retractDistance = config.retractDistance;

% Automatically increase writing time if estimated
% M1-M3 velocities/accelerations exceed the limits.
autoSlowWritingForJoints = config.autoSlowWritingForJoints;

% Video settings
fps = config.fps;
homeHoldTime = config.homeHoldTime;
finalHoldTime = config.finalHoldTime;

% Output names
videoName = config.videoName;

angleCsvName = config.angleCsvName;

diagCsvName = config.diagCsvName;

m4PlotName = config.m4PlotName;

%% 4. SEARCH FOR A REACHABLE WRITING AREA

% The paper plane has horizontal paperRight and vertical world Z.

p.scale = 1;

if strlength(csvFile) == 0
    searchTraj = delta.motion.generateWritingPath(p,config.writingText);
else
    searchTraj = delta.io.readPositionCsv(csvFile,p.travelSpeed);
end

searchXY = [ ...
    searchTraj.x_mm, ...
    searchTraj.y_mm];

searchLift = searchTraj.z_mm;

% Candidate writing region parameters
scales = config.scales;
if strlength(csvFile) == 0 && ~strcmpi(strip(config.writingText,'both',' '),'UCLA')
    validateattributes(config.customWritingScale,{'numeric'},{'scalar','real','finite','positive'});
    scales = config.customWritingScale;
end

wallChoices = config.wallChoices;

heightChoices = config.heightChoices;

uMid0 = (min(searchXY(:,1))+max(searchXY(:,1)))/2;
vMid0 = (min(searchXY(:,2))+max(searchXY(:,2)))/2;

Ns = height(searchTraj);

coarseIdx = unique(round( ...
    linspace(1,Ns,min(Ns,100))));

mediumIdx = unique(round( ...
    linspace(1,Ns,min(Ns,400))));

found = false;

scale = NaN;
wallDistance = NaN;
zCenter = NaN;

fprintf('\nSearching for reachable writing location...\n');

for scaleTry = scales

    if found
        break;
    end

    for wallTry = wallChoices

        if found
            break;
        end

        for heightTry = heightChoices

            % Transform paper coordinates to world XYZ.
            tipTry = delta.kinematics.paperToWorld(scaleTry*(searchXY(:,1)-uMid0), ...
                scaleTry*(searchXY(:,2)-vMid0),searchLift, ...
                wallTry,heightTry,wallNormal,paperRight);
            centerTry = tipTry - penOffset;

            good = checkPoints( ...
                centerTry,coarseIdx, ...
                e,m,lower,upper,angleLimit);

            if good
                good = checkPoints( ...
                    centerTry,mediumIdx, ...
                    e,m,lower,upper,angleLimit);
            end

            % Verify approach and retraction.
            if good

                parkingTry = centerTry(1,:) + ...
                    -retractDistance*wallNormal;

                safeTry = centerTry(end,:) + ...
                    -retractDistance*wallNormal;

                for a = linspace(0,1,11)

                    pointA = parkingTry + ...
                        a*(centerTry(1,:)-parkingTry);

                    pointB = centerTry(end,:) + ...
                        a*(safeTry-centerTry(end,:));

                    if ~poseValid(pointA, ...
                            e,m,lower,upper,angleLimit) || ...
                       ~poseValid(pointB, ...
                            e,m,lower,upper,angleLimit)

                        good = false;
                        break;
                    end
                end
            end

            if good && checkPoints(centerTry,1:Ns,e,m,lower,upper,angleLimit)
                % Sampling is for screening. Validate the actual retimed
                % path before accepting a placement near a joint limit.
                p.scale = scaleTry;
                if strlength(csvFile) == 0
                    candidate = delta.motion.generateWritingPath(p,config.writingText);
                else
                    candidate = searchTraj;
                    candidate.x_mm = scaleTry*candidate.x_mm;
                    candidate.y_mm = scaleTry*candidate.y_mm;
                    if config.profileCsvMotion
                        candidate = delta.motion.retimePositionPath(candidate,p);
                    end
                end
                candidateTip = delta.kinematics.paperToWorld(candidate.x_mm-scaleTry*uMid0, ...
                    candidate.y_mm-scaleTry*vMid0,candidate.z_mm, ...
                    wallTry,heightTry,wallNormal,paperRight);
                good = checkPoints(candidateTip-penOffset,1:height(candidate), ...
                    e,m,lower,upper,angleLimit);
            else
                good = false;
            end

            if good
                traj = candidate;
                found = true;

                scale = scaleTry;
                wallDistance = wallTry;
                zCenter = heightTry;

                break;
            end
        end
    end
end

assert(found, ...
    ['No reachable writing area found. ', ...
     'Check geometry, scale, and wall candidates.']);

%% 5. TRANSFORM THE ACCEPTED WRITING PATH
N = height(traj);
u = traj.x_mm - scale*uMid0;
v = traj.y_mm - scale*vMid0;
penDown = logical(traj.penDown);
tPathOriginal = traj.time_s;
tipPath = delta.kinematics.paperToWorld(u,v,traj.z_mm,wallDistance,zCenter,wallNormal,paperRight);
centerPath = tipPath - penOffset;

% Positions before/after writing
parkCenter = centerPath(1,:) - ...
    retractDistance*wallNormal;

safeCenter = centerPath(end,:) - ...
    retractDistance*wallNormal;

%% 6. COMPUTE JOINT ANGLES USING ZAIN'S IK

qPath = zeros(N,3);

for k = 1:N

    qPath(k,:) = delta.kinematics.solvePosition( ...
        centerPath(k,:),e,m,lower,upper);

    assert(isreal(qPath(k,:)) && ...
           all(isfinite(qPath(k,:))) && ...
           all(abs(qPath(k,:))<=angleLimit), ...
           'Unreachable writing point %d.',k);
end

% Verify representative positions with FK
verifyIdx = unique([ ...
    1, ...
    N, ...
    round(linspace(1,N,min(N,300)))]);

for k = verifyIdx

    [xk,yk,zk] = delta.kinematics.forward( ...
        qPath(k,1),qPath(k,2),qPath(k,3), ...
        e,m,lower,upper);

    assert(all(isfinite([xk yk zk])) && ...
           norm([xk yk zk]-centerPath(k,:))<1, ...
           'IK/FK mismatch at point %d.',k);
end

%% 7. ADJUST WRITING TIME FOR JOINT LIMITS

writeTimeScale = 1;

if autoSlowWritingForJoints

    qVel0 = zeros(N,3);
    qAcc0 = zeros(N,3);

    for j = 1:3

        qVel0(:,j) = gradient( ...
            qPath(:,j),tPathOriginal);

        qAcc0(:,j) = gradient( ...
            qVel0(:,j),tPathOriginal);
    end

    peakSpeed = max(abs(qVel0),[],1);
    peakAccel = max(abs(qAcc0),[],1);

    writeTimeScale = max([ ...
        1, ...
        peakSpeed./qMaxSpeed, ...
        sqrt(peakAccel./qMaxAccel)]);

    assert(isfinite(writeTimeScale), ...
        'Invalid writing time scale.');
end

tPath = ...
    (tPathOriginal-tPathOriginal(1))*writeTimeScale;

writeTime = tPath(end);

fprintf('\nWriting duration: %.3f s\n',writeTime);
fprintf('Time scaling factor: %.3f\n',writeTimeScale);

%% 8. PREPARE HOME AND PARKING TRANSITIONS

parkQ = delta.kinematics.solvePosition( ...
    parkCenter,e,m,lower,upper);

safeQ = delta.kinematics.solvePosition( ...
    safeCenter,e,m,lower,upper);

assert(isreal([parkQ safeQ]) && ...
       all(isfinite([parkQ safeQ])), ...
       'Invalid parking or safe joint angles.');

homeToParkProfile = delta.motion.synchronizedJointMove( ...
    homeQ,parkQ,qMaxSpeed,qMaxAccel);

safeToHomeProfile = delta.motion.synchronizedJointMove( ...
    safeQ,homeQ,qMaxSpeed,qMaxAccel);

% Validate Home transitions
for a = linspace(0,1,51)

    [s1,~,~] = delta.motion.evaluateProfile( ...
        homeToParkProfile, ...
        a*homeToParkProfile.totalTime);

    [s2,~,~] = delta.motion.evaluateProfile( ...
        safeToHomeProfile, ...
        a*safeToHomeProfile.totalTime);

    q1 = homeQ+s1*(parkQ-homeQ);
    q2 = safeQ+s2*(homeQ-safeQ);

    assert(jointPoseValid(q1, ...
        e,m,lower,upper,angleLimit) && ...
        jointPoseValid(q2, ...
        e,m,lower,upper,angleLimit), ...
        'Invalid Home transition.');
end

%% 9. CALCULATE WRITING REGION DIMENSIONS

drawMask = penDown;
uMin = min(u(drawMask));
uMax = max(u(drawMask));
vMin = min(v(drawMask));
vMax = max(v(drawMask));
writingWidth = uMax-uMin;
writingHeight = vMax-vMin;
corners = delta.kinematics.paperToWorld([uMin;uMax;uMax;uMin],[vMax;vMax;vMin;vMin], ...
    0,wallDistance,zCenter,wallNormal,paperRight);
regionCenter = mean(corners,1);
inkEdges = penDown(1:end-1) & penDown(2:end) & diff(traj.contourId)==0;

fprintf('\n=== WALL WRITING REGION ===\n');
fprintf('Scale: %.3f\n',scale);
fprintf('Wall heading: %.0f deg, distance: %.2f mm\n',writingYaw,wallDistance);
fprintf('Width: %.2f mm\n',writingWidth);
fprintf('Height: %.2f mm\n',writingHeight);

fprintf('Center: (%.2f, %.2f, %.2f) mm\n', ...
    regionCenter);

for k = 1:4

    fprintf('P%d: (%.2f, %.2f, %.2f) mm\n', ...
        k,corners(k,:));
end

%% 10. BUILD ALL MOTION PHASES

% M4: rest-to-rest trapezoidal rotation
assert(abs(homeYaw-writingYaw)>1e-8, ...
    'Choose different initialYaw and writingYaw values to demonstrate M4.');
m4Profile = delta.motion.trapezoidProfile( ...
    abs(homeYaw-writingYaw), ...
    m4MaxSpeed,m4MaxAccel);

% Approach and retraction
approachDistance = ...
    norm(centerPath(1,:)-parkCenter);

retractDistanceActual = ...
    norm(safeCenter-centerPath(end,:));

approachProfile = delta.motion.trapezoidProfile( ...
    approachDistance, ...
    approachMaxSpeed,approachMaxAccel);

retractProfile = delta.motion.trapezoidProfile( ...
    retractDistanceActual, ...
    approachMaxSpeed,approachMaxAccel);

phaseNames = { ...
    'Initial Symmetric Pose', ...
    'M4 Rotating Toward Wall', ...
    'Moving To Writing Area', ...
    'Approaching Wall', ...
    'Writing path', ...
    'Retracting Pen', ...
    'Returning To Home', ...
    'M4 Returning To Initial Angle', ...
    'Returned To Initial Pose'};

durations = [ ...
    homeHoldTime, ...
    m4Profile.totalTime, ...
    homeToParkProfile.totalTime, ...
    approachProfile.totalTime, ...
    writeTime, ...
    retractProfile.totalTime, ...
    safeToHomeProfile.totalTime, ...
    m4Profile.totalTime, ...
    finalHoldTime];

edges = [0,cumsum(durations)];

totalTime = edges(end);

nTotal = ceil(totalTime*fps)+1;

frameTimes = (0:nTotal-1)'/fps;


fprintf('\n=== PHASE DURATIONS ===\n');

for k = 1:numel(durations)

    fprintf('%d. %-32s %.2f s\n', ...
        k,phaseNames{k},durations(k));
end

fprintf('Total time: %.2f s\n',totalTime);
fprintf('Video frames: %d\n',nTotal);

plan = struct();
plan.m = m;
plan.e = e;
plan.rBase = rBase;
plan.rEnd = rEnd;
plan.upper = upper;
plan.lower = lower;
plan.upperPlatformRadius = upperPlatformRadius;
plan.lowerPlatformRadius = lowerPlatformRadius;
plan.rodSpacing = rodSpacing;
plan.penLength = penLength;
plan.pivotDrop = pivotDrop;
plan.angleLimit = angleLimit;
plan.motorAngles = motorAngles;
plan.circleResolution = circleResolution;
plan.upperDiskAlpha = upperDiskAlpha;
plan.lowerDiskAlpha = lowerDiskAlpha;
plan.homeQ = homeQ;
plan.homeYaw = homeYaw;
plan.writingYaw = writingYaw;
plan.yawDirection = yawDirection;
plan.wallNormal = wallNormal;
plan.paperRight = paperRight;
plan.fps = fps;
plan.videoName = videoName;
plan.angleCsvName = angleCsvName;
plan.diagCsvName = diagCsvName;
plan.m4PlotName = m4PlotName;
plan.N = N;
plan.u = u;
plan.v = v;
plan.tipPath = tipPath;
plan.inkEdges = inkEdges;
plan.wallDistance = wallDistance;
plan.zCenter = zCenter;
plan.scale = scale;
plan.writingWidth = writingWidth;
plan.writingHeight = writingHeight;
plan.corners = corners;
plan.writeTime = writeTime;
plan.writeTimeScale = writeTimeScale;
plan.homeToParkProfile = homeToParkProfile;
plan.safeToHomeProfile = safeToHomeProfile;
plan.m4Profile = m4Profile;
plan.approachProfile = approachProfile;
plan.retractProfile = retractProfile;
plan.approachDistance = approachDistance;
plan.retractDistanceActual = retractDistanceActual;
plan.parkCenter = parkCenter;
plan.safeCenter = safeCenter;
plan.centerPath = centerPath;
plan.parkQ = parkQ;
plan.safeQ = safeQ;
plan.phaseNames = phaseNames;
plan.totalTime = totalTime;
plan.edges = edges;
plan.tPath = tPath;
plan.nTotal = nTotal;
plan.frameTimes = frameTimes;
end

function good = poseValid(P,e,m,lower,upper,limit)

good = false;

try

    q = delta.kinematics.solvePosition(P,e,m,lower,upper);

    if ~isreal(q) || ...
            any(~isfinite(q)) || ...
            any(abs(q)>limit)

        return;
    end

    [x,y,z] = delta.kinematics.forward( ...
        q(1),q(2),q(3), ...
        e,m,lower,upper);

    xyz = [x y z];

    good = isreal(xyz) && ...
        all(isfinite(xyz)) && ...
        norm(xyz-P)<1;

catch

    good = false;
end

end

% ================================================================
% HELPER 3: CHECK MULTIPLE CARTESIAN POINTS
% ================================================================

function good = checkPoints( ...
    P,idx,e,m,lower,upper,limit)

good = true;

for k = idx

    if ~poseValid( ...
            P(k,:),e,m,lower,upper,limit)

        good = false;
        return;
    end
end

end

% ================================================================
% HELPER 4: CHECK JOINT-SPACE CONFIGURATION
% ================================================================

function good = jointPoseValid( ...
    q,e,m,lower,upper,limit)

good = false;

if ~isreal(q) || ...
        any(~isfinite(q)) || ...
        any(abs(q)>limit)

    return;
end

try

    [x,y,z] = delta.kinematics.forward( ...
        q(1),q(2),q(3), ...
        e,m,lower,upper);

    good = isreal([x y z]) && ...
        all(isfinite([x y z]));

catch

    good = false;
end

end

% ================================================================
% HELPER 5: SYNCHRONIZED THREE-MOTOR MOTION PROFILE
% ================================================================
