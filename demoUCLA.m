
%% ============================================================
% demoUCLA.m
%
% UCLA WRITING ANIMATION WITH VELOCITY AND ACCELERATION
%
% Required:
%   generateUCLAPath.m (acceleration-limited version)
%
% Outputs:
%   UCLA_acceleration_demo.mp4
%   UCLA_path_accel.csv
%   UCLA_acceleration_final.png
%
% No robot IK or FK required.
% ============================================================

clc;
clear;
close all;

%% 1. UCLA GEOMETRY

p.width = 60;          % mm
p.height = 70;         % mm
p.thickness = 12;      % mm
p.gap = 30;            % mm

% IMPORTANT:
% Scale geometry BEFORE motion planning.
p.scale = 0.60;

% Spatial / temporal sampling
p.spacing = 1;         % mm
p.sampleTime = 0.02;   % seconds

% Physical pen lift height
p.penLift = 10;        % mm

%% 2. VELOCITY LIMITS

p.drawSpeed = 20;      % mm/s
p.travelSpeed = 40;    % mm/s
p.liftSpeed = 10;      % mm/s

%% 3. ACCELERATION LIMITS

p.drawAccel = 100;     % mm/s^2
p.travelAccel = 150;   % mm/s^2
p.liftAccel = 80;      % mm/s^2

% Curve normal-acceleration limit
p.curveAccel = 100;    % mm/s^2

% Stop at corners with large direction changes
p.cornerAngleDeg = 20; % degrees

%% 4. VIDEO SETTINGS

fps = 30;

% 1.0 = actual planned time
% 2.0 = twice as fast
% 0.5 = slow motion
%
% This changes video playback only.
% It does not change trajectory timestamps.

playbackSpeed = 1.0;

% Hold completed UCLA for 2 seconds
holdSeconds = 2;

videoName = 'UCLA_acceleration_demo.mp4';

%% 5. GENERATE TRAJECTORY

assert(exist('generateUCLAPath','file') == 2, ...
    'Cannot find generateUCLAPath.m.');

traj = generateUCLAPath(p);

t = traj.time_s;

xyz = [ ...
    traj.x_mm, ...
    traj.y_mm, ...
    traj.z_mm];

penDown = traj.penDown;

N = height(traj);

assert(N >= 3, ...
    'Not enough trajectory samples.');

assert(all(diff(t) > 0), ...
    'Time must be strictly increasing.');

assert(all(isfinite(xyz(:))), ...
    'Trajectory has invalid positions.');

drawMask = penDown == 1;

assert(any(drawMask) && any(~drawMask), ...
    'Both pen-up and pen-down points are required.');

% Check that the new generator actually applies p.scale
expectedXMax = p.scale*(4*p.width+3*p.gap);

actualXMax = max(xyz(drawMask,1));

assert(abs(actualXMax-expectedXMax) < 0.5, ...
    ['The letter scale was not applied. ', ...
     'Please use the updated generateUCLAPath.m.']);

%% 6. CHECK PATH SPACING

dt = diff(t);

dxyz = diff(xyz,1,1);

ds = sqrt(sum(dxyz.^2,2));

assert(all(ds <= p.spacing+1e-6), ...
    'Some path steps exceed p.spacing.');

%% 7. ESTIMATE CARTESIAN VELOCITY

% Derivatives with respect to actual
% nonuniform trajectory timestamps.

vx = gradient(xyz(:,1),t);
vy = gradient(xyz(:,2),t);
vz = gradient(xyz(:,3),t);

speed = sqrt(vx.^2+vy.^2+vz.^2);

%% 8. ESTIMATE TANGENTIAL ACCELERATION

% Signed tangential acceleration:
% positive = speeding up
% negative = slowing down
%
% Numerical derivatives can show spikes
% at polyline corners.

accTan = gradient(speed,t);

% Limit GRAPH DISPLAY only.
% Raw acceleration remains unchanged.

accDisplayLimit = 2*max([ ...
    p.drawAccel, ...
    p.travelAccel, ...
    p.liftAccel]);

accGraph = max( ...
    -accDisplayLimit, ...
    min(accDisplayLimit,accTan));

%% 9. EXPORT TRAJECTORY CSV

writetable(traj,'UCLA_path_accel.csv');

fprintf('\n=== UCLA TRAJECTORY ===\n');

fprintf('Number of points: %d\n',N);

fprintf('Scale: %.2f\n',p.scale);

fprintf('Total planned time: %.2f s\n',t(end));

fprintf('Maximum spatial step: %.3f mm\n',max(ds));

fprintf('Maximum estimated speed: %.2f mm/s\n', ...
    max(speed));

fprintf('Maximum absolute estimated ', ...
    'tangential acceleration: %.2f mm/s^2\n', ...
    max(abs(accTan)));

%% 10. CALCULATE DRAWING DIMENSIONS

xDraw = xyz(drawMask,1);
yDraw = xyz(drawMask,2);

xMin = min(xDraw);
xMax = max(xDraw);

yMin = min(yDraw);
yMax = max(yDraw);

drawingWidth = xMax-xMin;
drawingHeight = yMax-yMin;

fprintf('Drawing width: %.2f mm\n',drawingWidth);
fprintf('Drawing height: %.2f mm\n',drawingHeight);

%% 11. PREPARE DRAWING REFERENCE

% Hide pen-up points, so only real
% writing strokes are displayed.

xReference = xyz(:,1);
yReference = xyz(:,2);

xReference(~drawMask) = NaN;
yReference(~drawMask) = NaN;

%% 12. CREATE FIGURE

fig = figure( ...
    'Color','w', ...
    'Position',[80 80 1400 750], ...
    'Renderer','opengl');

% ------------------------------------------------------------
% LEFT: UCLA WRITING VIEW
% ------------------------------------------------------------

axDraw = axes( ...
    'Parent',fig, ...
    'Position',[0.06 0.25 0.60 0.62]);

hold(axDraw,'on');
grid(axDraw,'on');

% Faint reference outline
plot(axDraw,xReference,yReference, ...
    'Color',[0.85 0.85 0.85], ...
    'LineWidth',1.4);

% Completed writing trace
hInk = plot(axDraw,NaN,NaN, ...
    'b-', ...
    'LineWidth',3);

% Current pen position
hPen = plot(axDraw,NaN,NaN, ...
    'ro', ...
    'MarkerSize',10, ...
    'MarkerFaceColor','r');

axis(axDraw,'equal');

marginX = max(10,0.05*drawingWidth);
marginY = max(10,0.15*drawingHeight);

xlim(axDraw,[xMin-marginX,xMax+marginX]);
ylim(axDraw,[yMin-marginY,yMax+marginY]);

xlabel(axDraw,'X (mm)');
ylabel(axDraw,'Y (mm)');

title(axDraw, ...
    'UCLA Acceleration-Limited Writing', ...
    'FontSize',15);

% ------------------------------------------------------------
% RIGHT TOP: SPEED VS TIME
% ------------------------------------------------------------

axSpeed = axes( ...
    'Parent',fig, ...
    'Position',[0.73 0.59 0.24 0.27]);

hold(axSpeed,'on');
grid(axSpeed,'on');

plot(axSpeed,t,speed, ...
    'Color',[0 0.55 0.65], ...
    'LineWidth',1.5);

speedYMax = max(1,1.15*max(speed));

xlim(axSpeed,[0,t(end)]);
ylim(axSpeed,[0,speedYMax]);

xlabel(axSpeed,'Time (s)');
ylabel(axSpeed,'Speed (mm/s)');

title(axSpeed,'Pen-tip Speed');

% Current time cursor
hSpeedCursor = plot(axSpeed, ...
    [0 0],[0 speedYMax], ...
    'r--','LineWidth',1.3);

hSpeedPoint = plot(axSpeed, ...
    NaN,NaN,'ro', ...
    'MarkerFaceColor','r');

% ------------------------------------------------------------
% RIGHT BOTTOM: ACCELERATION VS TIME
% ------------------------------------------------------------

axAcc = axes( ...
    'Parent',fig, ...
    'Position',[0.73 0.19 0.24 0.27]);

hold(axAcc,'on');
grid(axAcc,'on');

plot(axAcc,t,accGraph, ...
    'Color',[0.85 0.45 0.10], ...
    'LineWidth',1.3);

yline(axAcc,0,'k:');

xlim(axAcc,[0,t(end)]);

ylim(axAcc, ...
    [-accDisplayLimit,accDisplayLimit]);

xlabel(axAcc,'Time (s)');
ylabel(axAcc,'a_t (mm/s^2)');

title(axAcc, ...
    'Estimated Tangential Acceleration');

hAccCursor = plot(axAcc, ...
    [0 0], ...
    [-accDisplayLimit accDisplayLimit], ...
    'r--','LineWidth',1.3);

hAccPoint = plot(axAcc, ...
    NaN,NaN,'ro', ...
    'MarkerFaceColor','r');

%% 13. STATUS TEXT

hStatus = annotation(fig,'textbox', ...
    [0.055 0.055 0.62 0.115], ...
    'String','Preparing animation...', ...
    'Interpreter','none', ...
    'FontName','Consolas', ...
    'FontSize',12, ...
    'BackgroundColor',[0.97 0.98 1], ...
    'EdgeColor',[0.75 0.80 0.88], ...
    'Margin',10, ...
    'FitBoxToText','off');

%% 14. PREPARE VIDEO OUTPUT

vid = VideoWriter(videoName,'MPEG-4');

vid.FrameRate = fps;
vid.Quality = 95;

% Number of frames follows trajectory duration
activeFrames = ceil(t(end)/playbackSpeed*fps)+1;

holdFrames = round(holdSeconds*fps);

totalFrames = activeFrames+holdFrames;

fprintf('\n=== VIDEO SETTINGS ===\n');

fprintf('FPS: %d\n',fps);

fprintf('Playback speed: %.2fx\n',playbackSpeed);

fprintf('Total frames: %d\n',totalFrames);

fprintf('Output: %s\n',videoName);

%% 15. CREATE WRITING ANIMATION

open(vid);

try

    for frame = 1:totalFrames

        % Convert video frame time to
        % physical trajectory time.

        currentTime = min( ...
            t(end), ...
            (frame-1)/fps*playbackSpeed);

        % Find the current trajectory segment.
        idx = find(t<=currentTime,1,'last');

        if idx>=N

            idx = N;
            currentPosition = xyz(end,:);

            currentPenDown = ...
                penDown(end)==1;

        else

            % Interpolate between two path samples.

            dtLocal = t(idx+1)-t(idx);

            alpha = ...
                (currentTime-t(idx))/dtLocal;

            currentPosition = ...
                (1-alpha)*xyz(idx,:) + ...
                alpha*xyz(idx+1,:);

            % The next row describes the
            % segment's pen state.

            currentPenDown = ...
                penDown(idx+1)==1;
        end

        %% A. UPDATE COMPLETED INK

        xTrace = xReference(1:idx);
        yTrace = yReference(1:idx);

        % Show the partially completed
        % segment when the pen is down.

        if idx<N

            if currentPenDown

                xTrace(end+1,1) = ...
                    currentPosition(1);

                yTrace(end+1,1) = ...
                    currentPosition(2);
            end
        end

        set(hInk, ...
            'XData',xTrace, ...
            'YData',yTrace);

        %% B. UPDATE PEN POSITION

        set(hPen, ...
            'XData',currentPosition(1), ...
            'YData',currentPosition(2));

        if currentPenDown

            set(hPen, ...
                'MarkerFaceColor','r', ...
                'MarkerEdgeColor','r');

            penState = 'PEN DOWN';

        else

            set(hPen, ...
                'MarkerFaceColor','w', ...
                'MarkerEdgeColor','r');

            penState = 'PEN UP';
        end

        %% C. GET CURRENT VELOCITY

        currentSpeed = interp1( ...
            t,speed,currentTime,'linear');

        %% D. GET CURRENT ACCELERATION

        currentAcc = interp1( ...
            t,accTan,currentTime,'linear');

        currentAccGraph = max( ...
            -accDisplayLimit, ...
            min(accDisplayLimit,currentAcc));

        %% E. CLASSIFY CURRENT MOTION

        accelerationThreshold = 5;

        if currentSpeed<1

            motionState = 'NEAR STOP';

        elseif currentAcc>accelerationThreshold

            motionState = 'ACCELERATING';

        elseif currentAcc< -accelerationThreshold

            motionState = 'DECELERATING';

        else

            motionState = 'NEAR CONSTANT SPEED';
        end

        %% F. UPDATE SPEED GRAPH CURSOR

        set(hSpeedCursor, ...
            'XData',[currentTime currentTime]);

        set(hSpeedPoint, ...
            'XData',currentTime, ...
            'YData',currentSpeed);

        %% G. UPDATE ACCELERATION GRAPH CURSOR

        set(hAccCursor, ...
            'XData',[currentTime currentTime]);

        set(hAccPoint, ...
            'XData',currentTime, ...
            'YData',currentAccGraph);

        %% H. UPDATE STATUS PANEL

        statusText = sprintf([ ...
            'Time: %.2f / %.2f s\n', ...
            'Pen: %s | Z: %.2f mm\n', ...
            'Speed: %.2f mm/s | a_t: %.2f mm/s^2\n', ...
            'Motion: %s'], ...
            currentTime,t(end), ...
            penState,currentPosition(3), ...
            currentSpeed,currentAcc, ...
            motionState);

        set(hStatus,'String',statusText);

        %% I. UPDATE FIGURE AND SAVE FRAME

        drawnow;

        writeVideo(vid,getframe(fig));

        if mod(frame,100)==0

            fprintf( ...
                'Rendered frame %d / %d\n', ...
                frame,totalFrames);
        end
    end

    close(vid);

catch ME

    close(vid);
    rethrow(ME);
end

%% 16. SAVE FINAL PREVIEW

saveas(fig,'UCLA_acceleration_final.png');

fprintf('\n=== COMPLETED ===\n');

fprintf('Video saved: %s\n', ...
    fullfile(pwd,videoName));

fprintf('CSV saved: %s\n', ...
    fullfile(pwd,'UCLA_path_accel.csv'));

fprintf('Preview saved: %s\n', ...
    fullfile(pwd,'UCLA_acceleration_final.png'));
