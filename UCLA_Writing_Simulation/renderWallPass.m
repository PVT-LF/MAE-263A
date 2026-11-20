
function result = renderWallPass(csvFile,config)
% ================================================================
% UCLA C263A - DELTA ROBOT WALL WRITING
%
% ROBOT GEOMETRY:
%   1. Circular upper and lower platforms
%   2. Platform dimensions entered as RADII
%   3. Automatic conversion to equivalent FK/IK geometry
%   4. Three attachment points spaced by 120 degrees
%
% SIMULATION FEATURES:
%   - Acceleration-limited UCLA path generation
%   - Automatic reachable writing area search
%   - Zain's forward / inverse kinematics
%   - Symmetric Home configuration
%   - M1-M3 synchronized motion profiles
%   - M4 trapezoidal acceleration/deceleration
%   - Vertical pen mounting offset
%   - Home -> Write -> Home sequence
%   - Persistent wall ink
%   - Writing region coordinates and dimensions
%   - MP4 video and 30 Hz motor CSV export
%   - Joint velocity/acceleration diagnostics
%
% REQUIRED FILES:
%   generateUCLAPath.m
%   calcForward.m
%   calcInverse.m
%
% UNITS:
%   Length: mm
%   Time: seconds
%   Angle: degrees
%
% WARNING:
%   Simulation only. Hardware geometry, collisions, actuator
%   limits, and motor calibration must be verified separately.
% ================================================================

arguments
    csvFile (1,1) string = ""
    config (1,1) struct = wallWritingConfig()
end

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

[homeX,homeY,homeZ] = calcForward( ...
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

%% 3. ACCELERATION-LIMITED UCLA PATH SETTINGS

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
    searchTraj = generateUCLAPath(p);
else
    searchTraj = readWallCsv(csvFile,p.travelSpeed);
end

searchXY = [ ...
    searchTraj.x_mm, ...
    searchTraj.y_mm];

searchLift = searchTraj.z_mm;

% Candidate writing region parameters
scales = config.scales;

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

            % Transform original UCLA points to world XYZ.
            tipTry = paperToWorld(scaleTry*(searchXY(:,1)-uMid0), ...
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
                    candidate = generateUCLAPath(p);
                else
                    candidate = searchTraj;
                    candidate.x_mm = scaleTry*candidate.x_mm;
                    candidate.y_mm = scaleTry*candidate.y_mm;
                    if config.profileCsvMotion
                        candidate = retimeWallCsv(candidate,p);
                    end
                end
                candidateTip = paperToWorld(candidate.x_mm-scaleTry*uMid0, ...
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
tipPath = paperToWorld(u,v,traj.z_mm,wallDistance,zCenter,wallNormal,paperRight);
centerPath = tipPath - penOffset;

% Positions before/after writing
parkCenter = centerPath(1,:) - ...
    retractDistance*wallNormal;

safeCenter = centerPath(end,:) - ...
    retractDistance*wallNormal;

%% 6. COMPUTE JOINT ANGLES USING ZAIN'S IK

qPath = zeros(N,3);

for k = 1:N

    qPath(k,:) = getIK( ...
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

    [xk,yk,zk] = calcForward( ...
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

parkQ = getIK( ...
    parkCenter,e,m,lower,upper);

safeQ = getIK( ...
    safeCenter,e,m,lower,upper);

assert(isreal([parkQ safeQ]) && ...
       all(isfinite([parkQ safeQ])), ...
       'Invalid parking or safe joint angles.');

homeToParkProfile = jointMoveProfile( ...
    homeQ,parkQ,qMaxSpeed,qMaxAccel);

safeToHomeProfile = jointMoveProfile( ...
    safeQ,homeQ,qMaxSpeed,qMaxAccel);

% Validate Home transitions
for a = linspace(0,1,51)

    [s1,~,~] = trapEval( ...
        homeToParkProfile, ...
        a*homeToParkProfile.totalTime);

    [s2,~,~] = trapEval( ...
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
corners = paperToWorld([uMin;uMax;uMax;uMin],[vMax;vMax;vMin;vMin], ...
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
m4Profile = trapProfile( ...
    abs(homeYaw-writingYaw), ...
    m4MaxSpeed,m4MaxAccel);

% Approach and retraction
approachDistance = ...
    norm(centerPath(1,:)-parkCenter);

retractDistanceActual = ...
    norm(safeCenter-centerPath(end,:));

approachProfile = trapProfile( ...
    approachDistance, ...
    approachMaxSpeed,approachMaxAccel);

retractProfile = trapProfile( ...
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

jointData = zeros(nTotal,5);
csvFrames = zeros(nTotal,1);
csvCount = 0;

m4VelAnalytic = zeros(nTotal,1);
m4AccAnalytic = zeros(nTotal,1);

fprintf('\n=== PHASE DURATIONS ===\n');

for k = 1:numel(durations)

    fprintf('%d. %-32s %.2f s\n', ...
        k,phaseNames{k},durations(k));
end

fprintf('Total time: %.2f s\n',totalTime);
fprintf('Video frames: %d\n',nTotal);

%% 11. CREATE VIDEO FIGURE

fig = figure( ...
    'Color','w','Visible','off', ...
    'Position',config.figurePosition, ...
    'Renderer','opengl');

% Position the 3D view beside the writing-region readout.
ax = axes( ...
    'Parent',fig, ...
    'Position',[0.35 0.22 0.60 0.56]);

hold(ax,'on');
grid(ax,'on');

xlabel(ax,'World X (mm)');
ylabel(ax,'World Y (mm)');
zlabel(ax,'World Z (mm)');

xlim(ax,[-280 280]);
ylim(ax,[-280 280]);
zlim(ax,[-400 60]);

daspect(ax,[1 1 1]);
axis(ax,'vis3d');

view(ax,config.cameraYaw,23);

set(ax, ...
    'FontSize',10, ...
    'Projection','perspective');

% Preserve your preferred zoom
camzoom(ax,1.3);

% World Z reference
plot3(ax, ...
    [0 0],[0 0],[-380 45], ...
    'k:','LineWidth',1);

%% 12. DRAW THE WRITING WALL

uWall = [min(u) max(u)] + config.wallMargin*[-1 1];
vWall = [min(v) max(v)] + config.wallMargin*[-1 1];
panel = paperToWorld(uWall([1 2 2 1]).',vWall([1 1 2 2]).',0, ...
    wallDistance,zCenter,wallNormal,paperRight);
patch(ax,'XData',panel(:,1),'YData',panel(:,2),'ZData',panel(:,3), ...
    'FaceColor',[0.75 0.86 0.97],'FaceAlpha',0.20, ...
    'EdgeColor',[0.4 0.5 0.7],'LineWidth',1.5);

if isfield(config,'previousPanels')
    for wallIndex = 1:numel(config.previousPanels)
        previous = config.previousPanels{wallIndex};
        patch(ax,'XData',previous(:,1),'YData',previous(:,2),'ZData',previous(:,3), ...
            'FaceColor',[0.75 0.86 0.97],'FaceAlpha',0.20, ...
            'EdgeColor',[0.4 0.5 0.7],'LineWidth',1.5);
    end
    previousInk = config.previousInk;
    plot3(ax,previousInk(:,1),previousInk(:,2),previousInk(:,3), ...
        'Color',[0.05 0.25 0.90],'LineWidth',3.5);
end

% Keep explicit breaks between contours, even when a CSV has no lift row.
inkTip = tipPath - 0.7*wallNormal;
inkXYZ = NaN(3*(N-1),3);
inkRows = find(inkEdges);
inkStart = 1+3*(inkRows-1);
inkXYZ(inkStart,:) = inkTip(inkRows,:);
inkXYZ(inkStart+1,:) = inkTip(inkRows+1,:);

hInk = plot3(ax,NaN,NaN,NaN, ...
    'Color',[0.05 0.25 0.90], ...
    'LineWidth',3.5);

%% 13. DRAW THE UPPER CIRCULAR PLATFORM

% This replaces the original triangular platform.

circleTheta = linspace( ...
    0,2*pi,circleResolution);

circleCos = cos(circleTheta);
circleSin = sin(circleTheta);

% Fixed upper disk centered at world (0,0,0)
baseCircleX = upperPlatformRadius*circleCos;
baseCircleY = upperPlatformRadius*circleSin;
baseCircleZ = zeros(size(circleTheta));

% Filled circular disk
patch(ax, ...
    'XData',baseCircleX, ...
    'YData',baseCircleY, ...
    'ZData',baseCircleZ, ...
    'FaceColor',[0.65 0.75 0.90], ...
    'FaceAlpha',upperDiskAlpha, ...
    'EdgeColor',[0.10 0.15 0.25], ...
    'LineWidth',2.5);

% Fixed motor mounting points
baseJoints = zeros(3,3);

for i = 1:3

    R = rotZdeg(motorAngles(i));

    % Three points on the circle circumference
    baseJoints(:,i) = ...
        R*[0;-upperPlatformRadius;0];

    B = baseJoints(:,i);

    plot3(ax, ...
        B(1),B(2),B(3), ...
        'ko', ...
        'MarkerFaceColor','k', ...
        'MarkerSize',7);

    text(ax, ...
        B(1),B(2),B(3)+15, ...
        sprintf('M%d',i), ...
        'FontWeight','bold', ...
        'FontSize',10);
end

% Mark fixed platform center
plot3(ax,0,0,0, ...
    'k.', ...
    'MarkerSize',13);

%% 14. CREATE THE MOVING CIRCULAR PLATFORM

% A filled circular disk that moves with the platform center.
% The platform remains horizontal, consistent with Delta FK/IK.

hMovingDisk = patch(ax, ...
    'XData',NaN(size(circleTheta)), ...
    'YData',NaN(size(circleTheta)), ...
    'ZData',NaN(size(circleTheta)), ...
    'FaceColor',[0.60 0.85 0.70], ...
    'FaceAlpha',lowerDiskAlpha, ...
    'EdgeColor',[0.10 0.25 0.15], ...
    'LineWidth',2.5);

%% 15. CREATE ROBOT ARM GRAPHICS

colors = [ ...
    0.15 0.45 0.85; ...
    0.95 0.50 0.15; ...
    0.10 0.65 0.40];

hUpper = gobjects(1,3);

hLowerA = gobjects(1,3);
hLowerB = gobjects(1,3);

hElbowBar = gobjects(1,3);
hPlatformBar = gobjects(1,3);

for i = 1:3

    hUpper(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',colors(i,:), ...
        'LineWidth',5);

    hLowerA(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',colors(i,:), ...
        'LineWidth',2.5);

    hLowerB(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',colors(i,:), ...
        'LineWidth',2.5);

    hElbowBar(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',[0.15 0.15 0.15], ...
        'LineWidth',4);

    hPlatformBar(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',[0.15 0.15 0.15], ...
        'LineWidth',4);
end

%% 16. CREATE M4, PEN MOUNT, AND PEN GRAPHICS

% Vertical bracket below moving circular disk
hMotorFrames = gobjects(4,3);
frameColors = [0.82 0.13 0.17; 0.12 0.57 0.20; 0.14 0.29 0.88];
for motor = 1:4
    for axisIndex = 1:3
        hMotorFrames(motor,axisIndex) = plot3(ax,NaN,NaN,NaN, ...
            'Color',frameColors(axisIndex,:),'LineWidth',2);
    end
end

hPenMount = plot3(ax,NaN,NaN,NaN, ...
    'Color',[0.35 0.35 0.35], ...
    'LineWidth',6);

% M4 pivot
hPivot = plot3(ax,NaN,NaN,NaN, ...
    'ks', ...
    'MarkerFaceColor',[0.3 0.3 0.3], ...
    'MarkerSize',8);

% Horizontal rotating pen
hPen = plot3(ax,NaN,NaN,NaN, ...
    'm-','LineWidth',5);

% Pen tip
hTip = plot3(ax,NaN,NaN,NaN, ...
    'mo', ...
    'MarkerFaceColor','m', ...
    'MarkerSize',6);

% Home alignment guide
hCenterGuide = plot3(ax,NaN,NaN,NaN, ...
    'k--','LineWidth',1.5);

%% 17. FIXED INFORMATION PANEL

% Title above the 3D animation
hTitle = annotation(fig,'textbox', ...
    [0.33 0.825 0.64 0.15], ...
    'String','Delta Robot', ...
    'Interpreter','none', ...
    'FontName','Consolas', ...
    'FontSize',11, ...
    'FontWeight','bold', ...
    'HorizontalAlignment','center', ...
    'VerticalAlignment','middle', ...
    'BackgroundColor',[1 1 1], ...
    'EdgeColor','none', ...
    'FitBoxToText','off');

% Writing and platform geometry information
infoText = sprintf([ ...
    'WALL WRITING REGION\n\n', ...
    'Upper R: %.1f mm\n', ...
    'Lower R: %.1f mm\n', ...
    'Wall heading: %.0f deg\n', ...
    'Scale: %.2f\n\n', ...
    'Width:  %.1f mm\n', ...
    'Height: %.1f mm\n\n', ...
    'CORNERS XYZ (mm)\n\n', ...
    'P1 Top-left\n(%.1f, %.1f, %.1f)\n\n', ...
    'P2 Top-right\n(%.1f, %.1f, %.1f)\n\n', ...
    'P3 Bottom-right\n(%.1f, %.1f, %.1f)\n\n', ...
    'P4 Bottom-left\n(%.1f, %.1f, %.1f)\n\n', ...
    'Writing: %.1f s\n', ...
    'Retiming: %.2fx\n\n', ...
    'Frames: X red, Y green, Z blue'], ...
    upperPlatformRadius,lowerPlatformRadius, ...
    writingYaw,scale,writingWidth,writingHeight, ...
    corners(1,:),corners(2,:), ...
    corners(3,:),corners(4,:), ...
    writeTime,writeTimeScale);

annotation(fig,'textbox', ...
    [0.012 0.095 0.285 0.83], ...
    'String',infoText, ...
    'Interpreter','none', ...
    'FontName','Consolas', ...
    'FontSize',10, ...
    'BackgroundColor',[1 1 1], ...
    'EdgeColor',[0.75 0.80 0.88], ...
    'Margin',8, ...
    'VerticalAlignment','top', ...
    'FitBoxToText','off');

%% 18. CREATE VIDEO

if config.renderVideo
    vid = config.videoWriter;
end
figureCleanup = onCleanup(@() delete(fig));

fprintf('\nRendering Delta Robot...\n');

    for frame = 1:nTotal

        now = min(frameTimes(frame),totalTime);

        phase = find( ...
            now<=edges(2:end),1,'first');

        if isempty(phase)
            phase = 9;
        end

        tau = max(0,now-edges(phase));

        inkIndex = 0;
        targetCenter = [];

        yawRate = 0;
        yawAccel = 0;

        penDrawing = false;

        %% 19. DETERMINE CURRENT MOTION PHASE

        switch phase

            case 1
                % PHASE 1: Initial Home

                q = homeQ;
                yaw = homeYaw;

            case 2
                % PHASE 2: M4 rotates toward wall

                [turned,rate,accel] = ...
                    trapEval(m4Profile,tau);

                q = homeQ;

                yaw = homeYaw + yawDirection*turned;

                yawRate = yawDirection*rate;
                yawAccel = yawDirection*accel;

            case 3
                % PHASE 3: Home -> parking

                [s,~,~] = trapEval( ...
                    homeToParkProfile,tau);

                q = homeQ+s*(parkQ-homeQ);

                yaw = writingYaw;

            case 4
                % PHASE 4: Approach wall

                [s,~,~] = trapEval( ...
                    approachProfile,tau);

                targetCenter = parkCenter + ...
                    (s/max(approachDistance,eps))* ...
                    (centerPath(1,:)-parkCenter);

                q = getIK( ...
                    targetCenter,e,m,lower,upper);

                yaw = writingYaw;

            case 5
                % PHASE 5: Write UCLA

                tLocal = min(max(tau,0),writeTime);

                targetCenter = interp1( ...
                    tPath,centerPath,tLocal,'linear');

                q = getIK( ...
                    targetCenter,e,m,lower,upper);

                yaw = writingYaw;

                inkIndex = find( ...
                    tPath<=tLocal,1,'last');

                penDrawing = inkIndex<N && inkEdges(inkIndex);

            case 6
                % PHASE 6: Retract pen

                [s,~,~] = trapEval( ...
                    retractProfile,tau);

                targetCenter = centerPath(end,:) + ...
                    (s/max(retractDistanceActual,eps))* ...
                    (safeCenter-centerPath(end,:));

                q = getIK( ...
                    targetCenter,e,m,lower,upper);

                yaw = writingYaw;

                inkIndex = N;

            case 7
                % PHASE 7: Return M1-M3 to Home

                [s,~,~] = trapEval( ...
                    safeToHomeProfile,tau);

                q = safeQ+s*(homeQ-safeQ);

                yaw = writingYaw;

                inkIndex = N;

            case 8
                % PHASE 8: M4 returns to initial angle

                [turned,rate,accel] = ...
                    trapEval(m4Profile,tau);

                q = homeQ;

                yaw = writingYaw - yawDirection*turned;

                yawRate = -yawDirection*rate;
                yawAccel = -yawDirection*accel;

                inkIndex = N;

            otherwise
                % PHASE 9: Final Home hold

                q = homeQ;
                yaw = homeYaw;

                inkIndex = N;
        end

        %% 20. CHECK AND SAVE JOINT ANGLES

        assert(isreal(q) && ...
               all(isfinite(q)) && ...
               all(abs(q)<=angleLimit), ...
               'Invalid joint angles at frame %d.',frame);

        jointData(frame,:) = [ ...
            frameTimes(frame),q,yaw];

        % Record CSV samples while generating motion. A third identical
        % configuration replaces the previous hold endpoint.
        if csvCount >= 2 && ...
                isequal(jointData(frame,2:5),jointData(csvFrames(csvCount),2:5)) && ...
                isequal(jointData(frame,2:5),jointData(csvFrames(csvCount-1),2:5))
            csvFrames(csvCount) = frame;
        else
            csvCount = csvCount+1;
            csvFrames(csvCount) = frame;
        end

        m4VelAnalytic(frame) = yawRate;
        m4AccAnalytic(frame) = yawAccel;

        %% 21. COMPUTE PLATFORM CENTER USING FK

        [fx,fy,fz] = calcForward( ...
            q(1),q(2),q(3), ...
            e,m,lower,upper);

        platformCenter = [fx fy fz];

        assert(isreal(platformCenter) && ...
               all(isfinite(platformCenter)), ...
               'Invalid FK at frame %d.',frame);

        if ~isempty(targetCenter)

            assert(norm(platformCenter-targetCenter)<1, ...
                'FK/IK mismatch at frame %d.',frame);
        end

        if ~config.renderVideo
            continue;
        end
        C = platformCenter(:);

        %% 22. UPDATE THREE UPPER AND LOWER ARMS

        for i = 1:3

            R = rotZdeg(motorAngles(i));

            B = baseJoints(:,i);

            % Upper arm endpoint
            E = R*[ ...
                0;
                -rBase-upper*cosd(q(i));
                -upper*sind(q(i))];

            % Lower rod attachment on moving CIRCLE
            P = C+R*[0;-rEnd;0];

            % Separation of parallel lower rods
            O = R*[rodSpacing/2;0;0];

            setSegment(hUpper(i),B,E);
            armAxis = (E-B)/upper;
            hingeAxis = R(:,1);
            drawMotorFrame(hMotorFrames(i,:),B, ...
                [armAxis, hingeAxis, cross(armAxis,hingeAxis)],config.motorFrameLength);

            setSegment(hLowerA(i),E+O,P+O);
            setSegment(hLowerB(i),E-O,P-O);

            setSegment(hElbowBar(i),E-O,E+O);
            setSegment(hPlatformBar(i),P-O,P+O);
        end

        %% 23. UPDATE MOVING CIRCULAR PLATFORM

        % The moving disk stays horizontal.
        % It follows the FK-calculated platform center.

        movingCircleX = ...
            C(1)+lowerPlatformRadius*circleCos;

        movingCircleY = ...
            C(2)+lowerPlatformRadius*circleSin;

        movingCircleZ = ...
            C(3)+zeros(size(circleTheta));

        set(hMovingDisk, ...
            'XData',movingCircleX, ...
            'YData',movingCircleY, ...
            'ZData',movingCircleZ);

        %% 24. UPDATE VERTICAL PEN MOUNT AND M4

        % Vertical offset from moving disk center
        pivot = C+[0;0;-pivotDrop];

        % Horizontal pen rotates around world Z
        wristFrame = rotZdeg(yaw);
        penTip = pivot + penLength*wristFrame(:,1);
        drawMotorFrame(hMotorFrames(4,:),pivot,wristFrame,config.motorFrameLength);

        % Draw vertical mounting bracket
        setSegment(hPenMount,C,pivot);

        % Draw horizontal pen
        setSegment(hPen,pivot,penTip);

        % Draw pivot marker
        set(hPivot, ...
            'XData',pivot(1), ...
            'YData',pivot(2), ...
            'ZData',pivot(3));

        % Draw pen-tip marker
        set(hTip, ...
            'XData',penTip(1), ...
            'YData',penTip(2), ...
            'ZData',penTip(3));

        % Check vertical offset
        assert(abs((C(3)-pivot(3))-pivotDrop)<1e-9, ...
            'Vertical pen offset is incorrect.');

        %% 25. DISPLAY HOME ALIGNMENT GUIDE

        atHome = (phase<=2 || phase>=8);

        if atHome

            setSegment( ...
                hCenterGuide,[0;0;0],C);

        else

            set(hCenterGuide, ...
                'XData',NaN, ...
                'YData',NaN, ...
                'ZData',NaN);
        end

        %% 26. UPDATE WRITTEN UCLA INK

        if inkIndex>0

            inkShown = inkXYZ(1:3*(inkIndex-1),:);
            if phase==5 && penDrawing
                inkShown = [inkShown; inkTip(inkIndex,:); penTip(:).' - 0.7*wallNormal];
            end

            set(hInk, ...
                'XData',inkShown(:,1), ...
                'YData',inkShown(:,2), ...
                'ZData',inkShown(:,3));
        end

        %% 27. UPDATE VIDEO INFORMATION

        titleText = sprintf([ ...
            'Delta Robot | %s | t = %.2f s\n', ...
            'M1 %.1f  M2 %.1f  M3 %.1f  M4 %.1f deg\n', ...
            'M4 speed %.1f deg/s   ', ...
            'acceleration %.1f deg/s^2'], ...
            phaseNames{phase},now, ...
            q(1),q(2),q(3),yaw, ...
            yawRate,yawAccel);

        set(hTitle,'String',titleText);

        %% 28. SAVE VIDEO FRAME

        drawnow;

        writeVideo(vid,getframe(fig));

        if mod(frame,150)==0

            fprintf('Frame %d / %d\n',frame,nTotal);
        end
    end

clear figureCleanup

%% 29. EXPORT FOUR-MOTOR JOINT TRAJECTORY

assert(all(isfinite(jointData(:))), ...
    'Joint trajectory contains invalid values.');

assert(all(abs(jointData(end,2:4)-homeQ)<1e-6), ...
    'Final M1-M3 angles do not match Home.');

assert(abs(jointData(end,5)-homeYaw)<1e-6, ...
    'Final M4 angle does not match Home.');

jointTable = array2table( ...
    jointData(csvFrames(1:csvCount),:), ...
    'VariableNames',{ ...
    'time_s', ...
    'theta1_deg', ...
    'theta2_deg', ...
    'theta3_deg', ...
    'theta4_deg'});

writetable(jointTable,angleCsvName);

%% 30. CALCULATE JOINT VELOCITIES AND ACCELERATIONS

qd = zeros(nTotal,4);
qdd = zeros(nTotal,4);

for j = 1:4

    qd(:,j) = gradient( ...
        jointData(:,j+1),1/fps);

    qdd(:,j) = gradient( ...
        qd(:,j),1/fps);
end

%% 31. EXPORT DIAGNOSTICS CSV

diagData = [ ...
    frameTimes, ...
    jointData(:,2:5), ...
    qd, ...
    qdd, ...
    m4VelAnalytic, ...
    m4AccAnalytic];

diagNames = { ...
    'time_s', ...
    'theta1_deg', ...
    'theta2_deg', ...
    'theta3_deg', ...
    'theta4_deg', ...
    'omega1_deg_s', ...
    'omega2_deg_s', ...
    'omega3_deg_s', ...
    'omega4_deg_s', ...
    'alpha1_deg_s2', ...
    'alpha2_deg_s2', ...
    'alpha3_deg_s2', ...
    'alpha4_deg_s2', ...
    'omega4_planned_deg_s', ...
    'alpha4_planned_deg_s2'};

diagTable = array2table( ...
    diagData(csvFrames(1:csvCount),:),'VariableNames',diagNames);

writetable(diagTable,diagCsvName);

%% 32. SAVE M4 MOTION PROFILE IMAGE

fM4 = figure( ...
    'Color','w','Visible','off', ...
    'Position',[150 150 950 720]);

subplot(3,1,1);

plot( ...
    frameTimes,jointData(:,5), ...
    'LineWidth',1.5);

grid on;

ylabel('M4 angle (deg)');
title('M4 Trapezoidal Yaw Motion');

subplot(3,1,2);

plot( ...
    frameTimes,m4VelAnalytic, ...
    'LineWidth',1.5);

grid on;

ylabel('Speed (deg/s)');

subplot(3,1,3);

plot( ...
    frameTimes,m4AccAnalytic, ...
    'LineWidth',1.5);

grid on;

ylabel('Acceleration (deg/s^2)');
xlabel('Time (s)');

saveas(fM4,m4PlotName);
delete(fM4);

%% 33. FINAL REPORT

fprintf('\n=== EXPORT COMPLETE ===\n');

fprintf('Upper circular platform radius: %.2f mm\n', ...
    upperPlatformRadius);

fprintf('Lower circular platform radius: %.2f mm\n', ...
    lowerPlatformRadius);

fprintf('Vertical pen offset: %.2f mm\n',pivotDrop);

if config.renderVideo
    fprintf('Video: %s\n',videoName);
end

fprintf('Motor CSV: %s\n', ...
    fullfile(pwd,angleCsvName));

fprintf('Diagnostics CSV: %s\n', ...
    fullfile(pwd,diagCsvName));

fprintf('M4 profile: %s\n', ...
    fullfile(pwd,m4PlotName));

fprintf('Number of samples: %d\n',nTotal);

fprintf('Sample interval: %.6f s\n',1/fps);

fprintf('Final angles [M1 M2 M3 M4]: %.1f %.1f %.1f %.1f deg\n', ...
    jointData(end,2:5));

result.frameCount = nTotal;
result.joints = jointTable;
result.diagnostics = diagTable;
result.panel = panel;
result.ink = inkXYZ;

end

% ================================================================
% HELPER 1: INVERSE KINEMATICS
% ================================================================

function xyz = paperToWorld(u,v,lift,distance,centerZ,wallNormal,paperRight)
xyz = (distance-lift)*wallNormal + u*paperRight + (centerZ+v)*[0 0 1];
end

function q = getIK(P,e,m,lower,upper)

[a,b,c] = calcInverse( ...
    P(1),P(2),P(3), ...
    e,m,lower,upper);

q = [a b c];

end

% ================================================================
% HELPER 2: CHECK CARTESIAN REACHABILITY
% ================================================================

function good = poseValid(P,e,m,lower,upper,limit)

good = false;

try

    q = getIK(P,e,m,lower,upper);

    if ~isreal(q) || ...
            any(~isfinite(q)) || ...
            any(abs(q)>limit)

        return;
    end

    [x,y,z] = calcForward( ...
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

    [x,y,z] = calcForward( ...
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

function profile = jointMoveProfile( ...
    q0,q1,vLimit,aLimit)

D = abs(q1-q0);

active = D>1e-12;

if ~any(active)

    profile = trapProfile(0,1,1);
    return;
end

sSpeed = min( ...
    vLimit(active)./D(active));

sAccel = min( ...
    aLimit(active)./D(active));

profile = trapProfile( ...
    1,sSpeed,sAccel);

end

% ================================================================
% HELPER 6: TRAPEZOIDAL / TRIANGULAR VELOCITY PROFILE
% ================================================================

function profile = trapProfile( ...
    distance,vMax,aMax)

assert(distance>=0 && ...
       vMax>0 && aMax>0, ...
       'Invalid motion profile limits.');

profile.D = distance;
profile.a = aMax;

if distance<1e-12

    profile.vPeak = 0;
    profile.tAcc = 0;
    profile.tCruise = 0;
    profile.dAcc = 0;
    profile.totalTime = 0;

    return;
end

dAccAtVMax = vMax^2/(2*aMax);

if 2*dAccAtVMax<=distance

    % Trapezoidal profile
    profile.vPeak = vMax;

    profile.tAcc = vMax/aMax;

    profile.dAcc = dAccAtVMax;

    profile.tCruise = ...
        (distance-2*dAccAtVMax)/vMax;

else

    % Triangular profile
    profile.vPeak = sqrt(distance*aMax);

    profile.tAcc = profile.vPeak/aMax;

    profile.dAcc = distance/2;

    profile.tCruise = 0;
end

profile.totalTime = ...
    2*profile.tAcc+profile.tCruise;

end

% ================================================================
% HELPER 7: EVALUATE MOTION PROFILE
% ================================================================

function [s,v,a] = trapEval(profile,t)

if profile.D<1e-12 || t<=0

    s = 0;
    v = 0;
    a = 0;

elseif t>=profile.totalTime

    s = profile.D;
    v = 0;
    a = 0;

elseif t<profile.tAcc

    a = profile.a;

    v = a*t;

    s = 0.5*a*t^2;

elseif t<profile.tAcc+profile.tCruise

    a = 0;

    v = profile.vPeak;

    s = profile.dAcc+ ...
        v*(t-profile.tAcc);

else

    td = ...
        t-profile.tAcc-profile.tCruise;

    a = -profile.a;

    v = profile.vPeak-profile.a*td;

    s = profile.dAcc + ...
        profile.vPeak*profile.tCruise + ...
        profile.vPeak*td-0.5*profile.a*td^2;
end

s = min(profile.D,max(0,s));

end

% ================================================================
% HELPER 8: ROTATION MATRIX ABOUT WORLD Z AXIS
% ================================================================

function R = rotZdeg(a)

R = [ ...
    cosd(a), -sind(a), 0;
    sind(a),  cosd(a), 0;
    0,        0,       1];

end

% ================================================================
% HELPER 9: UPDATE 3D LINE SEGMENT
% ================================================================

function drawMotorFrame(handles,origin,basis,lengthMm)
for axisIndex = 1:3
    setSegment(handles(axisIndex),origin,origin + lengthMm*basis(:,axisIndex));
end
end

function setSegment(h,A,B)

set(h, ...
    'XData',[A(1) B(1)], ...
    'YData',[A(2) B(2)], ...
    'ZData',[A(3) B(3)]);

end
