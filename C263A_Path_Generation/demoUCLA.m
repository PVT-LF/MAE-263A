
clc; clear; close all;

%% 1. Set parameters
p.width = 60;        % mm
p.height = 70;       % mm
p.thickness = 12;    % mm
p.gap = 30;          % mm

p.spacing = Inf;     % Timed keyframes. Use a finite mm value for dense output.
p.penLift = 10;       % mm

p.drawSpeed = 20;    % mm/s
p.travelSpeed = 40;  % mm/s
p.liftSpeed = 10;    % mm/s

%% 2. Call the path generator
traj = generateUCLAPath(p);

%% 3. Validate trajectory data
dt = diff(traj.time_s);

xyz = [traj.x_mm, traj.y_mm, traj.z_mm];
ds = sqrt(sum(diff(xyz,1,1).^2,2));

assert(all(dt > 0), 'Time must be increasing.');
assert(all(ds <= p.spacing + 1e-6), ...
    'Some path steps exceed the spacing limit.');

assert(any(traj.penDown == 1), ...
    'No drawing points found.');

assert(any(traj.penDown == 0), ...
    'No pen-up points found.');

%% 4. Export trajectory as CSV
writetable(traj,'UCLA_path.csv');

%% 5. Prepare drawing data
xDraw = traj.x_mm;
yDraw = traj.y_mm;

% Hide all points where the pen is lifted
xDraw(traj.penDown == 0) = NaN;
yDraw(traj.penDown == 0) = NaN;

%% 6. Plot the results
figure('Color','w','Position',[100 150 1100 450]);

% Left: UCLA outlines
subplot(1,2,1);
plot(xDraw,yDraw,'b-','LineWidth',1.5);

axis equal;
grid on;

xlabel('X (mm)');
ylabel('Y (mm)');
title('UCLA Hollow Bold Writing Path');

xlim([-10 4*p.width+3*p.gap+10]);
ylim([-10 p.height+10]);

% Right: pen height vs time
subplot(1,2,2);
plot(traj.time_s,traj.z_mm, ...
    'r-','LineWidth',1.2);

grid on;

xlabel('Time (s)');
ylabel('Pen Height (mm)');
title('Pen-up / Pen-down Motion');

ylim([-1 p.penLift+2]);

%% 7. Save preview image
saveas(gcf,'UCLA_preview.png');

%% 8. Print summary
fprintf('Trajectory generated successfully!\n');
fprintf('Number of points: %d\n',height(traj));
fprintf('Total time: %.2f seconds\n',traj.time_s(end));
fprintf('Maximum step: %.3f mm\n',max(ds));
fprintf('CSV and preview image saved.\n');
