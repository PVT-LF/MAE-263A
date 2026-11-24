function path = generatePathCsv(csvFile,config,wallIndex)
% Generate the full acceleration-limited pen-tip trajectory.
arguments
    csvFile (1,1) string = ""
    config (1,1) struct = simulationConfig()
    wallIndex (1,1) double {mustBeInteger,mustBePositive} = 1
end
texts = string(config.writingText);
assert(isvector(texts) && (isscalar(texts) || numel(texts)==numel(config.writingYaws)), ...
    'Use one writingText for all walls or one string per selected wall.');
assert(wallIndex<=numel(config.writingYaws),'wallIndex exceeds the selected wall count.');
if isscalar(texts)
    text = texts;
else
    text = texts(wallIndex);
end
path = delta.motion.generateWritingPath(config.p,text);
if strlength(csvFile) == 0
    root = fileparts(mfilename('fullpath'));
    if strcmpi(strip(text,'both',' '),'UCLA')
        csvFile = fullfile(root,'data','ucla_positions.csv');
    else
        csvFile = fullfile(root,'output','writing_positions.csv');
    end
end
folder = fileparts(csvFile);
if strlength(folder)>0 && ~isfolder(folder)
    mkdir(folder);
end
path = delta.io.holdEndpoints(path);
writetable(path,csvFile);
fprintf('Generated %d position samples spanning %.2f seconds.\n',height(path),path.time_s(end));
end
