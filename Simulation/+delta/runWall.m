function result = runWall(csvFile,config)
% Plan, sample and optionally render one flat-wall writing pass.
plan = delta.motion.planWall(csvFile,config);
scene = delta.graphics.createWallScene(plan,config);
jointData = zeros(plan.nTotal,5);
csvFrames = zeros(plan.nTotal,1);
csvCount = 0;
m4VelAnalytic = zeros(plan.nTotal,1);
m4AccAnalytic = zeros(plan.nTotal,1);

%% 18. CREATE VIDEO

if config.renderVideo
    vid = config.videoWriter;
end
if config.renderVideo
    figureCleanup = onCleanup(@() delete(scene.fig));
end

fprintf('\nRendering Delta Robot...\n');

    for frame = 1:plan.nTotal

        now = min(plan.frameTimes(frame),plan.totalTime);

        phase = find( ...
            now<=plan.edges(2:end),1,'first');

        if isempty(phase)
            phase = 9;
        end

        tau = max(0,now-plan.edges(phase));

        inkIndex = 0;
        targetCenter = [];

        yawRate = 0;
        yawAccel = 0;

        penDrawing = false;

        %% 19. DETERMINE CURRENT MOTION PHASE

        switch phase

            case 1
                % PHASE 1: Initial Home

                q = plan.homeQ;
                yaw = plan.homeYaw;

            case 2
                % PHASE 2: M4 rotates toward wall

                [turned,rate,accel] = ...
                    delta.motion.evaluateProfile(plan.m4Profile,tau);

                q = plan.homeQ;

                yaw = plan.homeYaw + plan.yawDirection*turned;

                yawRate = plan.yawDirection*rate;
                yawAccel = plan.yawDirection*accel;

            case 3
                % PHASE 3: Home -> parking

                [s,~,~] = delta.motion.evaluateProfile( ...
                    plan.homeToParkProfile,tau);

                q = plan.homeQ+s*(plan.parkQ-plan.homeQ);

                yaw = plan.writingYaw;

            case 4
                % PHASE 4: Approach wall

                [s,~,~] = delta.motion.evaluateProfile( ...
                    plan.approachProfile,tau);

                targetCenter = plan.parkCenter + ...
                    (s/max(plan.approachDistance,eps))* ...
                    (plan.centerPath(1,:)-plan.parkCenter);

                q = delta.kinematics.solvePosition( ...
                    targetCenter,plan.e,plan.m,plan.lower,plan.upper);

                yaw = plan.writingYaw;

            case 5
                % PHASE 5: Write the selected path

                tLocal = min(max(tau,0),plan.writeTime);

                targetCenter = interp1( ...
                    plan.tPath,plan.centerPath,tLocal,'linear');

                q = delta.kinematics.solvePosition( ...
                    targetCenter,plan.e,plan.m,plan.lower,plan.upper);

                yaw = plan.writingYaw;

                inkIndex = find( ...
                    plan.tPath<=tLocal,1,'last');

                penDrawing = inkIndex<plan.N && plan.inkEdges(inkIndex);

            case 6
                % PHASE 6: Retract pen

                [s,~,~] = delta.motion.evaluateProfile( ...
                    plan.retractProfile,tau);

                targetCenter = plan.centerPath(end,:) + ...
                    (s/max(plan.retractDistanceActual,eps))* ...
                    (plan.safeCenter-plan.centerPath(end,:));

                q = delta.kinematics.solvePosition( ...
                    targetCenter,plan.e,plan.m,plan.lower,plan.upper);

                yaw = plan.writingYaw;

                inkIndex = plan.N;

            case 7
                % PHASE 7: Return M1-M3 to Home

                [s,~,~] = delta.motion.evaluateProfile( ...
                    plan.safeToHomeProfile,tau);

                q = plan.safeQ+s*(plan.homeQ-plan.safeQ);

                yaw = plan.writingYaw;

                inkIndex = plan.N;

            case 8
                % PHASE 8: M4 returns to initial angle

                [turned,rate,accel] = ...
                    delta.motion.evaluateProfile(plan.m4Profile,tau);

                q = plan.homeQ;

                yaw = plan.writingYaw - plan.yawDirection*turned;

                yawRate = -plan.yawDirection*rate;
                yawAccel = -plan.yawDirection*accel;

                inkIndex = plan.N;

            otherwise
                % PHASE 9: Final Home hold

                q = plan.homeQ;
                yaw = plan.homeYaw;

                inkIndex = plan.N;
        end

        %% 20. CHECK AND SAVE JOINT ANGLES

        assert(isreal(q) && ...
               all(isfinite(q)) && ...
               all(abs(q)<=plan.angleLimit), ...
               'Invalid joint angles at frame %d.',frame);

        jointData(frame,:) = [ ...
            plan.frameTimes(frame),q,yaw];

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

        [fx,fy,fz] = delta.kinematics.forward( ...
            q(1),q(2),q(3), ...
            plan.e,plan.m,plan.lower,plan.upper);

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

            R = delta.kinematics.rotateZ(plan.motorAngles(i));

            B = scene.baseJoints(:,i);

            % Upper arm endpoint
            E = R*[ ...
                0;
                -plan.rBase-plan.upper*cosd(q(i));
                -plan.upper*sind(q(i))];

            % Lower rod attachment on moving CIRCLE
            P = C+R*[0;-plan.rEnd;0];

            % Separation of parallel plan.lower rods
            O = R*[plan.rodSpacing/2;0;0];

            delta.graphics.drawSegment(scene.hUpper(i),B,E);
            armAxis = (E-B)/plan.upper;
            hingeAxis = R(:,1);
            delta.graphics.drawFrame(scene.hMotorFrames(i,:),B, ...
                [armAxis, hingeAxis, cross(armAxis,hingeAxis)],config.motorFrameLength);

            delta.graphics.drawSegment(scene.hLowerA(i),E+O,P+O);
            delta.graphics.drawSegment(scene.hLowerB(i),E-O,P-O);

            delta.graphics.drawSegment(scene.hElbowBar(i),E-O,E+O);
            delta.graphics.drawSegment(scene.hPlatformBar(i),P-O,P+O);
        end

        %% 23. UPDATE MOVING CIRCULAR PLATFORM

        % The moving disk stays horizontal.
        % It follows the FK-calculated platform center.

        movingCircleX = ...
            C(1)+plan.lowerPlatformRadius*scene.circleCos;

        movingCircleY = ...
            C(2)+plan.lowerPlatformRadius*scene.circleSin;

        movingCircleZ = ...
            C(3)+zeros(size(scene.circleTheta));

        set(scene.hMovingDisk, ...
            'XData',movingCircleX, ...
            'YData',movingCircleY, ...
            'ZData',movingCircleZ);

        %% 24. UPDATE VERTICAL PEN MOUNT AND M4

        % Vertical offset from moving disk center
        pivot = C+[0;0;-plan.pivotDrop];

        % Horizontal pen rotates around world Z
        wristFrame = delta.kinematics.rotateZ(yaw);
        penTip = pivot + plan.penLength*wristFrame(:,1);
        delta.graphics.drawFrame(scene.hMotorFrames(4,:),pivot,wristFrame,config.motorFrameLength);

        % Draw vertical mounting bracket
        delta.graphics.drawSegment(scene.hPenMount,C,pivot);

        % Draw horizontal pen
        delta.graphics.drawSegment(scene.hPen,pivot,penTip);

        % Draw pivot marker
        set(scene.hPivot, ...
            'XData',pivot(1), ...
            'YData',pivot(2), ...
            'ZData',pivot(3));

        % Draw pen-tip marker
        set(scene.hTip, ...
            'XData',penTip(1), ...
            'YData',penTip(2), ...
            'ZData',penTip(3));

        % Check vertical offset
        assert(abs((C(3)-pivot(3))-plan.pivotDrop)<1e-9, ...
            'Vertical pen offset is incorrect.');

        %% 25. DISPLAY HOME ALIGNMENT GUIDE

        atHome = (phase<=2 || phase>=8);

        if atHome

            delta.graphics.drawSegment( ...
                scene.hCenterGuide,[0;0;0],C);

        else

            set(scene.hCenterGuide, ...
                'XData',NaN, ...
                'YData',NaN, ...
                'ZData',NaN);
        end

        %% 26. UPDATE WRITTEN INK

        if inkIndex>0

            inkShown = scene.inkXYZ(1:3*(inkIndex-1),:);
            if phase==5 && penDrawing
                inkShown = [inkShown; scene.inkTip(inkIndex,:); penTip(:).' - 0.7*plan.wallNormal];
            end

            set(scene.hInk, ...
                'XData',inkShown(:,1), ...
                'YData',inkShown(:,2), ...
                'ZData',inkShown(:,3));
        end

        %% 27. UPDATE VIDEO INFORMATION

        set(scene.hTitle,'String','Delta Robot | Wall Writing');
        readoutText = sprintf([ ...
            'Wall %.0f° | %s | %.2f s\n', ...
            'M1 %.1f°   M2 %.1f°   M3 %.1f°   M4 %.1f°\n', ...
            'M4 speed %.1f deg/s   acceleration %.1f deg/s^2'], ...
            plan.writingYaw,plan.phaseNames{phase},now, ...
            q(1),q(2),q(3),yaw,yawRate,yawAccel);
        set(scene.hReadout,'String',readoutText);

        %% 28. SAVE VIDEO FRAME

        drawnow;

        writeVideo(vid,getframe(scene.fig));

        if mod(frame,150)==0

            fprintf('Frame %d / %d\n',frame,plan.nTotal);
        end
    end

clear figureCleanup

%% 29. EXPORT FOUR-MOTOR JOINT TRAJECTORY

assert(all(isfinite(jointData(:))), ...
    'Joint trajectory contains invalid values.');

assert(all(abs(jointData(end,2:4)-plan.homeQ)<1e-6), ...
    'Final M1-M3 angles do not match Home.');

assert(abs(jointData(end,5)-plan.homeYaw)<1e-6, ...
    'Final M4 angle does not match Home.');

jointTable = array2table( ...
    jointData(csvFrames(1:csvCount),:), ...
    'VariableNames',{ ...
    'time_s', ...
    'theta1_deg', ...
    'theta2_deg', ...
    'theta3_deg', ...
    'theta4_deg'});

writetable(jointTable,plan.angleCsvName);

%% 30. CALCULATE JOINT VELOCITIES AND ACCELERATIONS

qd = zeros(plan.nTotal,4);
qdd = zeros(plan.nTotal,4);

for j = 1:4

    qd(:,j) = gradient( ...
        jointData(:,j+1),1/plan.fps);

    qdd(:,j) = gradient( ...
        qd(:,j),1/plan.fps);
end

%% 31. EXPORT DIAGNOSTICS CSV

diagData = [ ...
    plan.frameTimes, ...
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

writetable(diagTable,plan.diagCsvName);

%% 32. SAVE M4 MOTION PROFILE IMAGE

fM4 = figure( ...
    'Color','w','Visible','off', ...
    'Position',[150 150 950 720]);

subplot(3,1,1);

plot( ...
    plan.frameTimes,jointData(:,5), ...
    'LineWidth',1.5);

grid on;

ylabel('M4 angle (deg)');
title('M4 Trapezoidal Yaw Motion');

subplot(3,1,2);

plot( ...
    plan.frameTimes,m4VelAnalytic, ...
    'LineWidth',1.5);

grid on;

ylabel('Speed (deg/s)');

subplot(3,1,3);

plot( ...
    plan.frameTimes,m4AccAnalytic, ...
    'LineWidth',1.5);

grid on;

ylabel('Acceleration (deg/s^2)');
xlabel('Time (s)');

saveas(fM4,plan.m4PlotName);
delete(fM4);

%% 33. FINAL REPORT

fprintf('\n=== EXPORT COMPLETE ===\n');

fprintf('Upper circular platform radius: %.2f mm\n', ...
    plan.upperPlatformRadius);

fprintf('Lower circular platform radius: %.2f mm\n', ...
    plan.lowerPlatformRadius);

fprintf('Vertical pen offset: %.2f mm\n',plan.pivotDrop);

if config.renderVideo
    fprintf('Video: %s\n',plan.videoName);
end

fprintf('Motor CSV: %s\n', ...
    fullfile(pwd,plan.angleCsvName));

fprintf('Diagnostics CSV: %s\n', ...
    fullfile(pwd,plan.diagCsvName));

fprintf('M4 profile: %s\n', ...
    fullfile(pwd,plan.m4PlotName));

fprintf('Number of samples: %d\n',plan.nTotal);

fprintf('Sample interval: %.6f s\n',1/plan.fps);

fprintf('Final angles [M1 M2 M3 M4]: %.1f %.1f %.1f %.1f deg\n', ...
    jointData(end,2:5));

result.frameCount = plan.nTotal;
result.joints = jointTable;
result.diagnostics = diagTable;
result.panel = scene.panel;
result.ink = scene.inkXYZ;

end
