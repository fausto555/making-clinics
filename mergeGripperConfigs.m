function config = mergeGripperConfigs(timeVec, cfgCells)
    config = nan(length(timeVec), 2);
    for k = 1:length(cfgCells)
        cfg = cfgCells{k};
        idx = ~isnan(cfg(:,1));
        config(idx, :) = cfg(idx, :);
    end
    config = [timeVec', config];
end
