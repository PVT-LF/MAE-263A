function traj = retimePositionPath(traj,p)
% Apply motion profiles without changing the CSV polyline or its holds.
xyz = [traj.x_mm traj.y_mm traj.z_mm];
durations = diff(traj.time_s);
displacement = diff(xyz,1,1);
drawing = traj.penDown(1:end-1) == 1 & traj.penDown(2:end) == 1 & ...
    diff(traj.contourId) == 0;

% A move block has one speed and acceleration limit. Split at holds, contact
% transitions, and contour changes so the velocity planner stops there.
draw = 1;
travel = 2;
lift = 3;
dwell = 4;
kind = repmat(travel,size(durations));
kind(drawing) = draw;
kind(abs(displacement(:,3)) > 1e-10) = lift;
kind(vecnorm(displacement,2,2) <= 1e-10) = dwell;
speeds = [p.drawSpeed p.travelSpeed p.liftSpeed];
accelerations = [p.drawAccel p.travelAccel p.liftAccel];
rows = [0 xyz(1,:) traj.penDown(1) traj.contourId(1)];

first = 1;
while first <= numel(kind)
    last = first;
    motion = kind(first);
    contour = traj.contourId(first+1);
    if motion ~= dwell
        while last < numel(kind) && kind(last+1) == motion && ...
                traj.contourId(last+2) == contour
            last = last+1;
        end
    end

    initial = rows(end,1);
    if motion == dwell
        rows(end+1,:) = [initial+durations(first), xyz(first+1,:), ...
            traj.penDown(first+1), contour];
    else
        inserted = size(rows,1)+1;
        rows = delta.motion.appendSpeedProfile(rows,xyz(first:last+1,:), ...
            speeds(motion),accelerations(motion),p.curveAccel, ...
            p.spacing,p.sampleTime,p.cornerAngleDeg,motion==draw,contour);
        % The CSV duration is a lower bound for each block. Slowing a
        % generated profile preserves its acceleration and speed bounds.
        factor = max(1,sum(durations(first:last))/(rows(end,1)-initial));
        rows(inserted:end,1) = initial + factor*(rows(inserted:end,1)-initial);
        rows(end,5:6) = [traj.penDown(last+1) traj.contourId(last+1)];
    end
    first = last+1;
end

traj = array2table(rows,'VariableNames',traj.Properties.VariableNames);
end
