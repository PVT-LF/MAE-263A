function result = simulateWriting(csvFile,config)
% Write the CSV on each selected wall in a continuous home-to-home sequence.
arguments
    csvFile (1,1) string = ""
    config (1,1) struct = simulationConfig()
end
% Visit selected walls in the supplied order.
headings = config.writingYaws;
validateattributes(headings,{'numeric'},{'vector','nonempty','real','finite'});
assert(all(ismember(headings,[0 90 180 -90])),'Use wall headings 0, 90, 180, or -90.');
assert(numel(unique(headings))==numel(headings),'Select each wall once.');

texts = repmat("",size(headings));
if strlength(csvFile) == 0
    assert(isstring(config.writingText) || (ischar(config.writingText) && isrow(config.writingText)), ...
        'writingText must be a string or a list of strings.');
    configured = string(config.writingText);
    assert(isvector(configured) && (isscalar(configured) || numel(configured)==numel(headings)), ...
        'Use one writingText for all walls or one string per selected wall.');
    if isscalar(configured)
        configured = repmat(configured,size(headings));
    end
    texts = reshape(configured,size(headings));
    for wallIndex = 1:numel(headings)
        delta.motion.textStrokes(texts(wallIndex),config.p.width,config.p.height, ...
            config.p.thickness,config.p.gap);
    end
end

% A shared home heading makes successive passes join without a jump.
if ~isfield(config,'initialYaw')
    config.initialYaw = headings(1)+config.homeYawOffset;
end
validateattributes(config.initialYaw,{'numeric'},{'scalar','real','finite'});
if config.initialYaw < -180 || config.initialYaw > 180
    config.initialYaw = mod(config.initialYaw+180,360)-180;
end
if config.initialYaw == -180
    config.initialYaw = 180;
end
if config.initialYaw == headings(1)
    config.initialYaw = mod(headings(1)+360,360)-180;
    if config.initialYaw == -180
        config.initialYaw = 180;
    end
end

outputs = {config.videoName,config.angleCsvName,config.diagCsvName,config.m4PlotName};
for outputIndex = 1:numel(outputs)
    folder = fileparts(outputs{outputIndex});
    if ~isempty(folder) && ~isfolder(folder)
        mkdir(folder);
    end
end

temporary = tempname;
mkdir(temporary);
temporaryCleanup = onCleanup(@() rmdir(temporary,'s'));
config.previousPanels = {};
config.previousInk = zeros(0,3);
result.writingYaws = headings;
result.writingText = texts;
result.initialYaw = config.initialYaw;
result.wallEndTimes = zeros(size(headings));
result.frameCount = 0;
result.joints = table();
result.diagnostics = table();
if config.renderVideo
    writer = VideoWriter(config.videoName,'MPEG-4');
    writer.FrameRate = config.fps;
    writer.Quality = 95;
    open(writer);
    writerCleanup = onCleanup(@() close(writer));
    config.videoWriter = writer;
end
for wallIndex = 1:numel(headings)
    pass = config;
    pass.writingYaw = headings(wallIndex);
    pass.writingText = texts(wallIndex);
    pass.angleCsvName = fullfile(temporary,'joints.csv');
    pass.diagCsvName = fullfile(temporary,'diagnostics.csv');
    pass.m4PlotName = fullfile(temporary,'profile.png');
    fprintf('\nWall %d of %d, heading %.0f degrees\n', ...
        wallIndex,numel(headings),pass.writingYaw);
    rendered = delta.runWall(csvFile,pass);
    timeOffset = 0;
    if wallIndex > 1
        timeOffset = result.joints.time_s(end) + 1/config.fps;
        assert(all(abs(result.joints{end,2:5}-rendered.joints{1,2:5})<1e-6), ...
            'The wall passes must join at the same home pose.');
    end
    rendered.joints.time_s = rendered.joints.time_s + timeOffset;
    rendered.diagnostics.time_s = rendered.diagnostics.time_s + timeOffset;
    result.wallEndTimes(wallIndex) = rendered.joints.time_s(end);
    result.frameCount = result.frameCount + rendered.frameCount;
    result.joints = delta.io.holdEndpoints([result.joints; rendered.joints]);
    result.diagnostics = delta.io.holdEndpoints([result.diagnostics; rendered.diagnostics]);
    config.previousPanels{end+1} = rendered.panel;
    config.previousInk = [config.previousInk; rendered.ink; NaN(1,3)];
end
if config.renderVideo
    clear writerCleanup
end
writetable(result.joints,config.angleCsvName);
writetable(result.diagnostics,config.diagCsvName);

fig = figure('Visible','off','Color','w');
figureCleanup = onCleanup(@() delete(fig));
names = {'theta4_deg','omega4_planned_deg_s','alpha4_planned_deg_s2'};
labels = {'M4 yaw (deg)','Speed (deg/s)','Acceleration (deg/s^2)'};
for panelIndex = 1:3
    subplot(3,1,panelIndex);
    plot(result.diagnostics.time_s,result.diagnostics.(names{panelIndex}));
    ylabel(labels{panelIndex});
    grid on;
end
xlabel('Time (s)');
saveas(fig,config.m4PlotName);
fprintf('Completed %d walls, %d frames, %.2f seconds.\n', ...
    numel(headings),result.frameCount,result.frameCount/config.fps);
end
