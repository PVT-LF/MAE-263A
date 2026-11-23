function path = generatePathCsv(csvFile,config)
% Generate the full acceleration-limited pen-tip trajectory.
arguments
    csvFile (1,1) string = ""
    config (1,1) struct = simulationConfig()
end
path = delta.motion.generateWritingPath(config.p,config.writingText);
if strlength(csvFile) == 0
    root = fileparts(mfilename('fullpath'));
    if strcmpi(strip(config.writingText,'both',' '),'UCLA')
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
