function data = compressStationaryRuns(data)
% Keep the first and last timestamp of each unchanged configuration run.
if height(data) < 3
    return
end
names = data.Properties.VariableNames;
jointNames = {'theta1_deg','theta2_deg','theta3_deg','theta4_deg'};
if all(ismember(jointNames,names))
    % Diagnostic velocities and accelerations do not define the configuration.
    state = data{:,jointNames};
else
    state = data{:,~strcmp(names,'time_s')};
end
same = all(state(2:end,:) == state(1:end-1,:),2);
keep = [true; ~(same(1:end-1) & same(2:end)); true];
data = data(keep,:);
end
