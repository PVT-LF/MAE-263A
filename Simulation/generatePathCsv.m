function path = generatePathCsv(csvFile,config)
% Generate the full acceleration-limited UCLA pen-tip trajectory.
arguments
    csvFile (1,1) string = fullfile(fileparts(mfilename('fullpath')),'data','ucla_positions.csv')
    config (1,1) struct = simulationConfig()
end
folder = fileparts(csvFile);
if strlength(folder)>0 && ~isfolder(folder)
    mkdir(folder);
end
path = delta.motion.generateUclaPath(config.p);
path = delta.io.holdEndpoints(path);
writetable(path,csvFile);
fprintf('Generated %d position samples spanning %.2f seconds.\n',height(path),path.time_s(end));
end
