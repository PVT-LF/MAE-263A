function traj = readPositionCsv(file, untimedSpeed)
% Read pen-tip positions in paper coordinates. Positive Z lifts from the wall.
data = readtable(file,'TextType','string');
if ismember('time_s',data.Properties.VariableNames)
    data = delta.io.holdEndpoints(data);
end
columns = string(data.Properties.VariableNames);
required = ["x_mm","y_mm","z_mm"];
assert(all(ismember(required,columns)) && height(data) >= 2, ...
    'Provide at least two CSV rows with x_mm, y_mm, z_mm columns.');

xyz = data{:,cellstr(required)};
validateattributes(xyz,{'numeric'},{'real','finite'});
assert(all(xyz(:,3) >= -1e-8),'CSV z_mm must be nonnegative.');
xyz(abs(xyz(:,3)) <= 1e-8,3) = 0;
contact = xyz(:,3) == 0;
penDown = contact;
if ismember("penDown",columns)
    validateattributes(data.penDown,{'numeric','logical'},{'real','finite'});
    assert(all(ismember(data.penDown,[0 1])) && all(~data.penDown | contact), ...
        'penDown must be 0 or 1, with 1 only on the wall.');
    penDown = logical(data.penDown);
end
contour = ones(height(data),1);
if ismember("contourId",columns)
    validateattributes(data.contourId,{'numeric'},{'real','finite'});
    contour = data.contourId;
end

distance = vecnorm(diff(xyz),2,2);
duplicate = distance <= 1e-10 & diff(double(penDown)) == 0 & diff(contour) == 0;
if ismember("time_s",columns)
    validateattributes(data.time_s,{'numeric'},{'real','finite'});
    keep = [true; ~(duplicate & diff(data.time_s) == 0)];
    time = data.time_s(keep);
    assert(all(diff(time)>0),'CSV timestamps must increase after removing duplicates.');
    time = time-time(1);
else
    keep = [true; ~duplicate];
    dt = vecnorm(diff(xyz(keep,:)),2,2)/untimedSpeed;
    % A state-only row can break ink without adding a timed dwell.
    time = [0; cumsum(max(dt,1e-6))];
end
xyz = xyz(keep,:);
penDown = penDown(keep);
contour = contour(keep);
assert(any(penDown(1:end-1) & penDown(2:end) & diff(contour)==0 & ...
    vecnorm(diff(xyz),2,2)>1e-10),'The CSV must include a nonzero drawing stroke.');
traj = table(time,xyz(:,1),xyz(:,2),xyz(:,3),double(penDown),contour, ...
    'VariableNames',{'time_s','x_mm','y_mm','z_mm','penDown','contourId'});
end
