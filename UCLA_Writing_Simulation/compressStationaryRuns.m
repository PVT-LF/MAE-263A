function data = compressStationaryRuns(data)
% Keep both timed endpoints of each run with identical non-time values.
if height(data) < 3
    return
end
names = data.Properties.VariableNames;
state = data{:,~strcmp(names,'time_s')};
same = all(state(2:end,:) == state(1:end-1,:),2);
keep = [true; ~(same(1:end-1) & same(2:end)); true];
data = data(keep,:);
end
