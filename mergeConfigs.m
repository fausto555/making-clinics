function config = mergeConfigs(timeVec, segments)
    config = [timeVec', vertcat(segments{:})];
end
