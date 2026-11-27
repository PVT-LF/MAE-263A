
function makeDeltaUCLAVideo_v3_0()
% ================================================================
% UCLA C263A - DELTA WALL WRITING, V3.0
%
% Uses acceleration-limited generateUCLAPath.m (the UPDATED one).
% Geometry is scaled BEFORE path timing; no fixed 26 s writing phase.
% M4: trapezoidal speed profile for BOTH 180-degree yaw moves.
% M1-M3: synchronized trapezoidal joint-space Home transitions.
% Outputs: MP4, 30-Hz joint angle CSV, diagnostic CSV and M4 plot.
%
% Required MATLAB files in the same folder / on MATLAB path:
%   generateUCLAPath.m    (acceleration-limited revision)
%   calcInverse.m         (Zain)
%   calcForward.m         (Zain)
%
% All physical dimensions: mm; motor angles: degrees; time: s.
% Hardware WARNING: collision, actual motor limits, offsets,
% direction and current/load MUST be verified before real playback.
% ================================================================

clc;
close all;

%% 1. DELTA GEOMETRY - UPDATE AFTER CAD IS FINALIZED

e = 155.9;             % moving platform triangle SIDE LENGTH
m = 225.2;             % fixed platform triangle SIDE LENGTH
lower = 200;           % lower parallel rod length
upper = 100;           % upper motor arm length
rodSpacing = 14;       % graphics only; not used by IK
penLength = 65;        % horizontal pivot-to-tip distance
pivotDrop = 15;        % pivot below moving platform center
angleLimit = 85;       % provisional M1-M3 angular limit (+/- deg)
motorAngles = [0 120 -120];

% NOTE: e,m are SIDE LENGTHS, not the radii quoted in group chat.
% Confirm the actual definition of radii with the CAD team.
rBase = m*tand(30)/2;
rEnd  = e*tand(30)/2;

%% 2. HOME CONFIGURATION

homeQ = [30 30 30];
homeYaw = 180;         % pen initially points toward world -X
writingYaw = 0;        % pen points toward wall along world +X

[homeX,homeY,homeZ] = calcForward( ...
    homeQ(1),homeQ(2),homeQ(3),e,m,lower,upper);
homeCenter = [homeX homeY homeZ];
assert(all(isfinite(homeCenter)) && isreal(homeCenter), ...
    'Invalid Home pose from FK.');
assert(norm(homeCenter(1:2)) < 1e-4, ...
    'Home should be centered on the world Z axis.');
assert(all(abs(homeQ) <= angleLimit), ...
    'Home violates the motor angle limit.');

%% 3. ACCELERATION-LIMITED UCLA GENERATOR SETTINGS

p.width = 60;
p.height = 70;
p.thickness = 12;
p.gap = 30;
p.spacing = 1;            % maximum spatial step (mm)
p.sampleTime = 0.02;      % maximum generator sample time (s)
p.penLift = 10;           % stays 10 mm even if letters are scaled

p.drawSpeed = 20;         % mm/s
p.travelSpeed = 40;       % mm/s
p.liftSpeed = 10;         % mm/s
p.drawAccel = 100;        % mm/s^2 (tangential)
p.travelAccel = 150;      % mm/s^2
p.liftAccel = 80;         % mm/s^2
p.curveAccel = 100;       % mm/s^2 (normal acceleration)
p.cornerAngleDeg = 20;    % >= 20 deg corner -> exact stop

% Joint speed/acceleration LIMITS FOR SIMULATION ONLY.
% Do not treat these as certified MX-28AR operating limits.
qMaxSpeed = [45 45 45];   % deg/s, M1-M3
qMaxAccel = [90 90 90];   % deg/s^2, M1-M3
m4MaxSpeed = 90;          % deg/s, M4
m4MaxAccel = 180;         % deg/s^2, M4

approachMaxSpeed = 15;    % mm/s
approachMaxAccel = 80;    % mm/s^2
retractDistance = 8;      % mm, away from writing wall

% Stretch ONLY the pen-writing phase if the IK joint angles
% would exceed these provisional M1-M3 speed/acceleration limits.
% This can make the final video longer than the original path.
autoSlowWritingForJoints = true;

fps = 30;
homeHoldTime = 1;
finalHoldTime = 2;

videoName = 'Delta_UCLA_Wall_Writing_v3.0.mp4';
angleCsvName = 'Delta_UCLA_Joint_Trajectory_v3_0.csv';
diagCsvName = 'Delta_UCLA_Joint_Diagnostics_v3_0.csv';
m4PlotName = 'Delta_UCLA_M4_Profile_v3_0.png';

%% 4. SEARCH FOR REACHABLE WRITING LOCATION (GEOMETRY ONLY)

% Search is performed using unscaled letter geometry; a scale is
% applied to the XY artwork, but not to the normal pen-lift distance.
p.scale = 1;
searchTraj = generateUCLAPath(p);
searchXY = [searchTraj.x_mm searchTraj.y_mm];
searchLift = searchTraj.z_mm;

% Guard against accidentally using the OLD constant-speed generator:
% the new generator must use p.scale. Confirm more thoroughly below.
scales = 0.70:-0.05:0.15;
wallChoices = [85 95 105 75];
heightChoices = [-290 -300 -280 -310 -270];

uMid0 = (min(searchXY(:,1)) + max(searchXY(:,1)))/2;
vMid0 = (min(searchXY(:,2)) + max(searchXY(:,2)))/2;

Ns = height(searchTraj);
coarseIdx = unique(round(linspace(1,Ns,min(Ns,100))));
mediumIdx = unique(round(linspace(1,Ns,min(Ns,400))));

found = false;
scale = NaN;
wallX = NaN;
zCenter = NaN;

fprintf('\nSearching for a kinematically reachable writing area...\n');

for scaleTry = scales
    if found, break; end

    for wallTry = wallChoices
        if found, break; end

        for heightTry = heightChoices
            tipTry = [ ...
                wallTry - searchLift, ...
                -scaleTry*(searchXY(:,1)-uMid0), ...
                heightTry + scaleTry*(searchXY(:,2)-vMid0)];
            centerTry = tipTry - ...
                repmat([penLength 0 -pivotDrop],Ns,1);

            good = checkPoints(centerTry,coarseIdx, ...
                e,m,lower,upper,angleLimit);
            if good
                good = checkPoints(centerTry,mediumIdx, ...
                    e,m,lower,upper,angleLimit);
            end

            % Verify approach and retract at this candidate.
            if good
                parkingTry = centerTry(1,:) + [-retractDistance 0 0];
                safeTry = centerTry(end,:) + [-retractDistance 0 0];
                for a = linspace(0,1,11)
                    pointA = parkingTry + a*(centerTry(1,:)-parkingTry);
                    pointB = centerTry(end,:) + a*(safeTry-centerTry(end,:));
                    if ~poseValid(pointA,e,m,lower,upper,angleLimit) || ...
                       ~poseValid(pointB,e,m,lower,upper,angleLimit)
                        good = false;
                        break;
                    end
                end
            end

            if good
                found = true;
                scale = scaleTry;
                wallX = wallTry;
                zCenter = heightTry;
                break;
            end
        end
    end
end

assert(found, ['No reachable writing area was found. ', ...
    'Check geometry, wall positions and scale candidates.']);

%% 5. REGENERATE SCALED ARTWORK WITH CORRECT ACCELERATION TIMING

% CRITICAL: p.scale is applied INSIDE generateUCLAPath BEFORE timing.
% DO NOT multiply the newly generated world XY coordinates by scale again.
p.scale = scale;
traj = generateUCLAPath(p);
N = height(traj);

u = traj.x_mm;
v = traj.y_mm;
lift = traj.z_mm;
tPathOriginal = traj.time_s;
penDown = traj.penDown;

assert(N > 2 && all(diff(tPathOriginal)>0), ...
    'The path must contain strictly increasing timestamps.');
assert(any(penDown==1) && any(penDown==0), ...
    'The pen-up / pen-down flags are missing.');

% Check whether the NEW generator actually honored p.scale.
% This distinguishes it from the user's original constant-speed file.
expectedMaxX = scale*(4*p.width + 3*p.gap);
actualMaxX = max(u(penDown==1));
assert(abs(actualMaxX-expectedMaxX)<0.5, ...
    ['generateUCLAPath.m did not apply p.scale. ', ...
     'Please replace it with the ACCELERATION-LIMITED version.']);

uMid = (min(u)+max(u))/2;
vMid = (min(v)+max(v))/2;

tipPath = [ ...
    wallX - lift, ...
    -(u-uMid), ...
    zCenter + (v-vMid)];

% Pen at yaw=0 points in +X; its pivot lies pivotDrop below center.
centerPath = tipPath - repmat([penLength 0 -pivotDrop],N,1);
parkCenter = centerPath(1,:) + [-retractDistance 0 0];
safeCenter = centerPath(end,:) + [-retractDistance 0 0];

% Solve IK at every generator sample, not just a few selected points.
qPath = zeros(N,3);
for k = 1:N
    qPath(k,:) = getIK(centerPath(k,:),e,m,lower,upper);
    assert(isreal(qPath(k,:)) && all(isfinite(qPath(k,:))) && ...
           all(abs(qPath(k,:)) <= angleLimit), ...
           'Unreachable writing path at sample %d.',k);
end

% Verify a representative set of solved points with FK as well.
verifyIdx = unique([1, N, round(linspace(1,N,min(N,300)))]);
for k = verifyIdx
    [xk,yk,zk] = calcForward( ...
        qPath(k,1),qPath(k,2),qPath(k,3), ...
        e,m,lower,upper);
    assert(all(isfinite([xk yk zk])) && ...
           norm([xk yk zk]-centerPath(k,:)) < 1, ...
           'IK/FK mismatch at writing point %d.',k);
end

% Global time stretching of the writing phase; geometry stays fixed.
% A global stretch factor r gives qdot/r and qddot/r^2.
writeTimeScale = 1;
if autoSlowWritingForJoints
    qVel0 = zeros(N,3);
    qAcc0 = zeros(N,3);
    for j = 1:3
        qVel0(:,j) = gradient(qPath(:,j),tPathOriginal);
        qAcc0(:,j) = gradient(qVel0(:,j),tPathOriginal);
    end
    peakSpeed = max(abs(qVel0),[],1);
    peakAccel = max(abs(qAcc0),[],1);
    writeTimeScale = max([1, ...
        peakSpeed./qMaxSpeed, ...
        sqrt(peakAccel./qMaxAccel)]);
    assert(isfinite(writeTimeScale), ...
        'Invalid writing retiming factor.');
end

tPath = (tPathOriginal-tPathOriginal(1))*writeTimeScale;
writeTime = tPath(end);

% Validate joint-space transitions across sampled IK/FK motion.
parkQ = getIK(parkCenter,e,m,lower,upper);
safeQ = getIK(safeCenter,e,m,lower,upper);
assert(all(isfinite([parkQ safeQ])) && ...
       isreal([parkQ safeQ]),'Invalid parking/safe IK.');

homeToParkProfile = jointMoveProfile(homeQ,parkQ, ...
    qMaxSpeed,qMaxAccel);
safeToHomeProfile = jointMoveProfile(safeQ,homeQ, ...
    qMaxSpeed,qMaxAccel);

for a = linspace(0,1,51)
    [s1,~,~] = trapEval(homeToParkProfile, ...
        a*homeToParkProfile.totalTime);
    [s2,~,~] = trapEval(safeToHomeProfile, ...
        a*safeToHomeProfile.totalTime);
    q1 = homeQ+s1*(parkQ-homeQ);
    q2 = safeQ+s2*(homeQ-safeQ);
    assert(jointPoseValid(q1,e,m,lower,upper,angleLimit) && ...
           jointPoseValid(q2,e,m,lower,upper,angleLimit), ...
           'Unreachable joint-space Home transition.');
end

%% 6. DRAWING REGION AND CORNERS

drawMask = penDown==1;
drawPoints = tipPath(drawMask,:);
Ymin = min(drawPoints(:,2));
Ymax = max(drawPoints(:,2));
Zmin = min(drawPoints(:,3));
Zmax = max(drawPoints(:,3));
writingWidth = Ymax-Ymin;
writingHeight = Zmax-Zmin;
corners = [ ...
    wallX Ymax Zmax; ...       % top left
    wallX Ymin Zmax; ...       % top right
    wallX Ymin Zmin; ...       % bottom right
    wallX Ymax Zmin];         % bottom left
regionCenter = [wallX,(Ymax+Ymin)/2,(Zmax+Zmin)/2];

fprintf('\n=== ACCELERATION-LIMITED WRITING AREA ===\n');
fprintf('Scale: %.2f\n',scale);
fprintf('Wall X: %.1f mm; center Z: %.1f mm\n',wallX,zCenter);
fprintf('Drawing size: %.1f x %.1f mm\n', ...
    writingWidth,writingHeight);
fprintf('Center XYZ: (%.1f, %.1f, %.1f) mm\n',regionCenter);
for k = 1:4
    fprintf('P%d: (%.1f, %.1f, %.1f) mm\n',k,corners(k,:));
end
fprintf('Generator writing time: %.2f s\n',tPathOriginal(end));
fprintf('Joint-safe time multiplier: %.3f\n',writeTimeScale);
fprintf('Retimed writing time: %.2f s\n',writeTime);

%% 7. BUILD TIME-LIMITED MOTION PHASES

% True trapezoidal profiles. M4 is NOT a fixed 3-second smoothstep.
m4Profile = trapProfile(abs(homeYaw-writingYaw), ...
    m4MaxSpeed,m4MaxAccel);
approachDistance = norm(centerPath(1,:)-parkCenter);
retractDistanceActual = norm(safeCenter-centerPath(end,:));
approachProfile = trapProfile(approachDistance, ...
    approachMaxSpeed,approachMaxAccel);
retractProfile = trapProfile(retractDistanceActual, ...
    approachMaxSpeed,approachMaxAccel);

phaseNames = { ...
    'Initial Symmetric Pose', ...
    'M4 Rotating Toward Wall', ...
    'Moving To Writing Area', ...
    'Approaching Wall', ...
    'Writing UCLA', ...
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

% Exactly uniform time stamps for video and motor CSV.
frameTimes = (0:nTotal-1)'/fps;
jointData = zeros(nTotal,5);
m4VelAnalytic = zeros(nTotal,1);
m4AccAnalytic = zeros(nTotal,1);

fprintf('\n=== PHASE DURATIONS ===\n');
for k = 1:numel(durations)
    fprintf('%d. %-32s %.2f s\n',k,phaseNames{k},durations(k));
end
fprintf('Total simulation: %.2f s; frames: %d at %d Hz\n', ...
    totalTime,nTotal,fps);

%% 8. INITIALIZE 3D VISUALIZATION

fig = figure('Color','w', ...
    'Position',[80 80 1360 760], ...
    'Renderer','opengl');
% Move the 3D view down to leave room for the title
ax = axes('Parent',fig, ...
    'Position',[0.35 0.22 0.60 0.56]);
hold(ax,'on'); grid(ax,'on');
xlabel(ax,'World X (mm)');
ylabel(ax,'World Y (mm)');
zlabel(ax,'World Z (mm)');
xlim(ax,[-280 280]);
ylim(ax,[-280 280]);
zlim(ax,[-400 60]);
daspect(ax,[1 1 1]);
axis(ax,'vis3d');

% Camera orientation
view(ax,160,23);

% Perspective projection
set(ax,'FontSize',10,'Projection','perspective');

% Zoom out to show the complete 3D coordinate system
camzoom(ax,1.3);

plot3(ax,[0 0],[0 0],[-380 45],'k:','LineWidth',1);

% Blue transparent wall, on X = wallX.
yMinWall = min(tipPath(:,2))-22;
yMaxWall = max(tipPath(:,2))+22;
zMinWall = min(tipPath(:,3))-22;
zMaxWall = max(tipPath(:,3))+22;
patch(ax, ...
    'XData',[wallX wallX wallX wallX], ...
    'YData',[yMinWall yMaxWall yMaxWall yMinWall], ...
    'ZData',[zMinWall zMinWall zMaxWall zMaxWall], ...
    'FaceColor',[0.75 0.86 0.97], ...
    'FaceAlpha',0.20, ...
    'EdgeColor',[0.4 0.5 0.7], ...
    'LineWidth',1.5);

% Wall ink stays visible through all return phases.
inkXYZ = [ ...
    (wallX-0.7)*ones(N,1),tipPath(:,2),tipPath(:,3)];
inkXYZ(~drawMask,:) = NaN;
hInk = plot3(ax,NaN,NaN,NaN, ...
    'Color',[0.05 0.25 0.90],'LineWidth',3.5);

% Fixed equilateral triangular platform and three motor mounts.
baseVertices = [ ...
    -m/2 m/2 0; ...
    -rBase -rBase 2*rBase; ...
    0 0 0];
baseOutline = [baseVertices baseVertices(:,1)];
plot3(ax,baseOutline(1,:),baseOutline(2,:),baseOutline(3,:), ...
    'k-','LineWidth',3);
baseJoints = zeros(3,3);
for i = 1:3
    R = rotZdeg(motorAngles(i));
    baseJoints(:,i) = R*[0;-rBase;0];
    B = baseJoints(:,i);
    plot3(ax,B(1),B(2),B(3),'ko', ...
        'MarkerFaceColor','k','MarkerSize',7);
    text(ax,B(1),B(2),B(3)+15,sprintf('M%d',i), ...
        'FontWeight','bold','FontSize',10);
end

platformLocalVertices = [ ...
    -e/2 e/2 0; ...
    -rEnd -rEnd 2*rEnd; ...
    0 0 0];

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
    hUpper(i) = plot3(ax,NaN,NaN,NaN,'Color',colors(i,:), ...
        'LineWidth',5);
    hLowerA(i) = plot3(ax,NaN,NaN,NaN,'Color',colors(i,:), ...
        'LineWidth',2.5);
    hLowerB(i) = plot3(ax,NaN,NaN,NaN,'Color',colors(i,:), ...
        'LineWidth',2.5);
    hElbowBar(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',[0.15 0.15 0.15],'LineWidth',4);
    hPlatformBar(i) = plot3(ax,NaN,NaN,NaN, ...
        'Color',[0.15 0.15 0.15],'LineWidth',4);
end
hPlatform = plot3(ax,NaN,NaN,NaN,'k-','LineWidth',3);
hPivot = plot3(ax,NaN,NaN,NaN,'ks', ...
    'MarkerFaceColor',[0.3 0.3 0.3],'MarkerSize',8);
hPen = plot3(ax,NaN,NaN,NaN,'m-','LineWidth',5);
hTip = plot3(ax,NaN,NaN,NaN,'mo', ...
    'MarkerFaceColor','m','MarkerSize',6);
hCenterGuide = plot3(ax,NaN,NaN,NaN,'k--','LineWidth',1.5);

%% Fixed information panel above the 3D animation

hTitle = annotation(fig,'textbox', ...
    [0.33 0.825 0.64 0.15], ...
    'String','Delta Robot V3.0', ...
    'Interpreter','none', ...
    'FontName','Consolas', ...
    'FontSize',11, ...
    'FontWeight','bold', ...
    'HorizontalAlignment','center', ...
    'VerticalAlignment','middle', ...
    'BackgroundColor',[1 1 1], ...
    'EdgeColor','none', ...
    'FitBoxToText','off');


% Fixed figure-space writing region information panel.
infoText = sprintf([ ...
    'UCLA WRITING REGION\n\n', ...
    'Wall X: %.1f mm\n', ...
    'Scale: %.2f\n\n', ...
    'Width:  %.1f mm\n', ...
    'Height: %.1f mm\n\n', ...
    'CORNERS XYZ (mm)\n\n', ...
    'P1 Top-left\n(%.1f, %.1f, %.1f)\n\n', ...
    'P2 Top-right\n(%.1f, %.1f, %.1f)\n\n', ...
    'P3 Bottom-right\n(%.1f, %.1f, %.1f)\n\n', ...
    'P4 Bottom-left\n(%.1f, %.1f, %.1f)\n\n', ...
    'Writing: %.1f s\n', ...
    'Retiming: %.2fx'], ...
    wallX,scale,writingWidth,writingHeight, ...
    corners(1,:),corners(2,:),corners(3,:),corners(4,:), ...
    writeTime,writeTimeScale);

annotation(fig,'textbox',[0.012 0.095 0.285 0.83], ...
    'String',infoText, ...
    'Interpreter','none', ...
    'FontName','Consolas', ...
    'FontSize',10, ...
    'BackgroundColor',[1 1 1], ...
    'EdgeColor',[0.75 0.80 0.88], ...
    'Margin',8, ...
    'VerticalAlignment','top', ...
    'FitBoxToText','off');

%% 9. RENDER ANIMATION + 30-HZ MOTOR CSV

vid = VideoWriter(videoName,'MPEG-4');
vid.FrameRate = fps;
vid.Quality = 95;
open(vid);
fprintf('\nRendering V3.0 video...\n');

try
    for frame = 1:nTotal
        now = min(frameTimes(frame),totalTime);
        phase = find(now<=edges(2:end),1,'first');
        if isempty(phase), phase = 9; end
        tau = max(0,now-edges(phase));

        inkIndex = 0;
        targetCenter = [];
        yawRate = 0;
        yawAccel = 0;
        penDrawing = false;

        switch phase
            case 1  % Home hold
                q = homeQ;
                yaw = homeYaw;

            case 2  % M4: 180 -> 0 deg, accelerated + decelerated
                [turned,rate,accel] = trapEval(m4Profile,tau);
                q = homeQ;
                yaw = homeYaw-turned;
                yawRate = -rate;
                yawAccel = -accel;

            case 3  % Three motors move Home -> parking
                [s,~,~] = trapEval(homeToParkProfile,tau);
                q = homeQ+s*(parkQ-homeQ);
                yaw = writingYaw;

            case 4  % Approach the wall with a trapezoid
                [s,~,~] = trapEval(approachProfile,tau);
                targetCenter = parkCenter + ...
                    (s/max(approachDistance,eps))* ...
                    (centerPath(1,:)-parkCenter);
                q = getIK(targetCenter,e,m,lower,upper);
                yaw = writingYaw;

            case 5  % Retimed ACCELERATION-LIMITED UCLA drawing
                tLocal = min(max(tau,0),writeTime);
                targetCenter = interp1( ...
                    tPath,centerPath,tLocal,'linear');
                q = getIK(targetCenter,e,m,lower,upper);
                yaw = writingYaw;
                inkIndex = find(tPath<=tLocal,1,'last');
                penDrawing = penDown(min(inkIndex+1,N))==1;

            case 6  % Retract pen away from wall
                [s,~,~] = trapEval(retractProfile,tau);
                targetCenter = centerPath(end,:) + ...
                    (s/max(retractDistanceActual,eps))* ...
                    (safeCenter-centerPath(end,:));
                q = getIK(targetCenter,e,m,lower,upper);
                yaw = writingYaw;
                inkIndex = N;

            case 7  % Three motors move safe -> Home
                [s,~,~] = trapEval(safeToHomeProfile,tau);
                q = safeQ+s*(homeQ-safeQ);
                yaw = writingYaw;
                inkIndex = N;

            case 8  % M4: 0 -> 180 deg, accelerated + decelerated
                [turned,rate,accel] = trapEval(m4Profile,tau);
                q = homeQ;
                yaw = writingYaw+turned;
                yawRate = rate;
                yawAccel = accel;
                inkIndex = N;

            otherwise  % Final Home hold
                q = homeQ;
                yaw = homeYaw;
                inkIndex = N;
        end

        assert(isreal(q) && all(isfinite(q)) && ...
               all(abs(q)<=angleLimit), ...
               'Joint angle limit / IK error at frame %d.',frame);

        % The CSV uses actual planned time: 1/fps interval.
        jointData(frame,:) = [frameTimes(frame),q,yaw];
        m4VelAnalytic(frame) = yawRate;
        m4AccAnalytic(frame) = yawAccel;

        [fx,fy,fz] = calcForward( ...
            q(1),q(2),q(3),e,m,lower,upper);
        platformCenter = [fx fy fz];
        assert(all(isfinite(platformCenter)) && ...
               isreal(platformCenter), ...
               'Invalid FK at frame %d.',frame);
        if ~isempty(targetCenter)
            assert(norm(platformCenter-targetCenter)<1, ...
                'FK/IK mismatch at frame %d.',frame);
        end

        % Reconstruct all three upper arms and twin lower rods.
        C = platformCenter(:);
        for i = 1:3
            R = rotZdeg(motorAngles(i));
            B = baseJoints(:,i);
            E = R*[0;-rBase-upper*cosd(q(i));-upper*sind(q(i))];
            P = C + R*[0;-rEnd;0];
            O = R*[rodSpacing/2;0;0];
            setSegment(hUpper(i),B,E);
            setSegment(hLowerA(i),E+O,P+O);
            setSegment(hLowerB(i),E-O,P-O);
            setSegment(hElbowBar(i),E-O,E+O);
            setSegment(hPlatformBar(i),P-O,P+O);
        end
        vertices = platformLocalVertices+C;
        outline = [vertices vertices(:,1)];
        set(hPlatform,'XData',outline(1,:), ...
            'YData',outline(2,:),'ZData',outline(3,:));

        % M4 yaw controls the orientation of the horizontal pen.
        pivot = C+[0;0;-pivotDrop];
        penTip = pivot+penLength*[cosd(yaw);sind(yaw);0];
        setSegment(hPen,pivot,penTip);
        set(hPivot,'XData',pivot(1), ...
            'YData',pivot(2),'ZData',pivot(3));
        set(hTip,'XData',penTip(1), ...
            'YData',penTip(2),'ZData',penTip(3));

        atHome = (phase<=2 || phase>=8);
        if atHome
            setSegment(hCenterGuide,[0;0;0],C);
        else
            set(hCenterGuide,'XData',NaN, ...
                'YData',NaN,'ZData',NaN);
        end

        % Keep all ink generated so far; hide pen-up travel samples.
        if inkIndex>0
            inkShown = inkXYZ(1:inkIndex,:);
            % Include the currently interpolated pen tip for visual
            % continuity during the drawing portion of the animation.
            if phase==5 && inkIndex<N && penDrawing
                inkShown(end+1,:) = [wallX-0.7,penTip(2),penTip(3)];
            end
            set(hInk,'XData',inkShown(:,1), ...
                'YData',inkShown(:,2), ...
                'ZData',inkShown(:,3));
        end

        titleText = sprintf([ ...
            'Delta Robot V3.0 | %s | t = %.2f s\n', ...
            'M1 %.1f  M2 %.1f  M3 %.1f  M4 %.1f deg\n', ...
            'M4 speed %.1f deg/s   acceleration %.1f deg/s^2'], ...
            phaseNames{phase},now,q(1),q(2),q(3),yaw, ...
            yawRate,yawAccel);
        set(hTitle,'String',titleText);

        drawnow;
        writeVideo(vid,getframe(fig));
        if mod(frame,150)==0
            fprintf('Frame %d / %d\n',frame,nTotal);
        end
    end
    close(vid);
catch ME
    close(vid);
    rethrow(ME);
end

%% 10. SAVE MOTOR CSV AND DIAGNOSTICS

assert(all(isfinite(jointData(:))), ...
    'Joint trajectory contains invalid values.');
assert(all(abs(jointData(end,2:4)-homeQ)<1e-6), ...
    'Final M1-M3 do not equal Home.');
assert(abs(jointData(end,5)-homeYaw)<1e-6, ...
    'Final M4 does not equal Home.');

jointTable = array2table(jointData, ...
    'VariableNames',{'time_s','theta1_deg','theta2_deg', ...
                     'theta3_deg','theta4_deg'});
writetable(jointTable,angleCsvName);

% Diagnostic velocities and accelerations are finite differences
% of the 30-Hz motor angles, not encoder feedback.
qd = zeros(nTotal,4);
qdd = zeros(nTotal,4);
for j = 1:4
    qd(:,j) = gradient(jointData(:,j+1),1/fps);
    qdd(:,j) = gradient(qd(:,j),1/fps);
end

% M4 analytical values are additionally saved to distinguish
% the planned profile from finite-difference estimates.
diagData = [frameTimes,jointData(:,2:5),qd,qdd, ...
    m4VelAnalytic,m4AccAnalytic];
diagNames = {'time_s','theta1_deg','theta2_deg', ...
    'theta3_deg','theta4_deg', ...
    'omega1_deg_s','omega2_deg_s', ...
    'omega3_deg_s','omega4_deg_s', ...
    'alpha1_deg_s2','alpha2_deg_s2', ...
    'alpha3_deg_s2','alpha4_deg_s2', ...
    'omega4_planned_deg_s','alpha4_planned_deg_s2'};
diagTable = array2table(diagData,'VariableNames',diagNames);
writetable(diagTable,diagCsvName);

% Simple M4 diagnostic preview
fM4 = figure('Color','w','Position',[150 150 950 720]);
subplot(3,1,1);
plot(frameTimes,jointData(:,5),'LineWidth',1.5); grid on;
ylabel('M4 angle (deg)'); title('M4 Trapezoidal Yaw Motion');
subplot(3,1,2);
plot(frameTimes,m4VelAnalytic,'LineWidth',1.5); grid on;
ylabel('Speed (deg/s)');
subplot(3,1,3);
plot(frameTimes,m4AccAnalytic,'LineWidth',1.5); grid on;
ylabel('Acceleration (deg/s^2)'); xlabel('Time (s)');
saveas(fM4,m4PlotName);

fprintf('\n=== EXPORT COMPLETE ===\n');
fprintf('MP4: %s\n',fullfile(pwd,videoName));
fprintf('Motor CSV: %s\n',fullfile(pwd,angleCsvName));
fprintf('Diagnostics: %s\n',fullfile(pwd,diagCsvName));
fprintf('M4 plot: %s\n',fullfile(pwd,m4PlotName));
fprintf('Samples: %d; interval: %.6f s\n',nTotal,1/fps);
fprintf('Final angles [M1 M2 M3 M4]: %.1f %.1f %.1f %.1f deg\n', ...
    jointData(end,2:5));

end

% ================================================================
% LOCAL FUNCTIONS
% ================================================================

function q = getIK(P,e,m,lower,upper)
[a,b,c] = calcInverse(P(1),P(2),P(3),e,m,lower,upper);
q = [a b c];
end

function good = poseValid(P,e,m,lower,upper,limit)
good = false;
try
    q = getIK(P,e,m,lower,upper);
    if ~isreal(q) || any(~isfinite(q)) || any(abs(q)>limit)
        return;
    end
    [x,y,z] = calcForward(q(1),q(2),q(3),e,m,lower,upper);
    xyz = [x y z];
    good = isreal(xyz) && all(isfinite(xyz)) && ...
        norm(xyz-P)<1;
catch
    good = false;
end
end

function good = checkPoints(P,idx,e,m,lower,upper,limit)
good = true;
for k = idx
    if ~poseValid(P(k,:),e,m,lower,upper,limit)
        good = false;
        return;
    end
end
end

function good = jointPoseValid(q,e,m,lower,upper,limit)
good = false;
if ~isreal(q) || any(~isfinite(q)) || any(abs(q)>limit)
    return;
end
try
    [x,y,z] = calcForward(q(1),q(2),q(3),e,m,lower,upper);
    good = isreal([x y z]) && all(isfinite([x y z]));
catch
    good = false;
end
end

function profile = jointMoveProfile(q0,q1,vLimit,aLimit)
% A normalized path fraction s in [0,1] synchronizes all 3 motors.
D = abs(q1-q0);
active = D>1e-12;
if ~any(active)
    profile = trapProfile(0,1,1);
    return;
end
sSpeed = min(vLimit(active)./D(active));
sAccel = min(aLimit(active)./D(active));
profile = trapProfile(1,sSpeed,sAccel);
end

function profile = trapProfile(distance,vMax,aMax)
% Rest-to-rest trapezoid (or triangle for short moves).
assert(distance>=0 && vMax>0 && aMax>0, ...
    'Invalid trapezoidal motion limits.');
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
if 2*dAccAtVMax <= distance
    profile.vPeak = vMax;
    profile.tAcc = vMax/aMax;
    profile.dAcc = dAccAtVMax;
    profile.tCruise = (distance-2*dAccAtVMax)/vMax;
else
    profile.vPeak = sqrt(distance*aMax);
    profile.tAcc = profile.vPeak/aMax;
    profile.dAcc = distance/2;
    profile.tCruise = 0;
end
profile.totalTime = 2*profile.tAcc+profile.tCruise;
end

function [s,v,a] = trapEval(profile,t)
% Position / velocity / acceleration of rest-to-rest motion.
if profile.D<1e-12 || t<=0
    s = 0; v = 0; a = 0;
elseif t >= profile.totalTime
    s = profile.D; v = 0; a = 0;
elseif t < profile.tAcc
    a = profile.a;
    v = a*t;
    s = 0.5*a*t^2;
elseif t < profile.tAcc+profile.tCruise
    a = 0;
    v = profile.vPeak;
    s = profile.dAcc+v*(t-profile.tAcc);
else
    td = t-profile.tAcc-profile.tCruise;
    a = -profile.a;
    v = profile.vPeak-profile.a*td;
    s = profile.dAcc+profile.vPeak*profile.tCruise+ ...
        profile.vPeak*td-0.5*profile.a*td^2;
end
s = min(profile.D,max(0,s));
end

function R = rotZdeg(a)
R = [cosd(a) -sind(a) 0; ...
     sind(a)  cosd(a) 0; ...
     0        0       1];
end

function setSegment(h,A,B)
set(h,'XData',[A(1) B(1)], ...
      'YData',[A(2) B(2)], ...
      'ZData',[A(3) B(3)]);
end
