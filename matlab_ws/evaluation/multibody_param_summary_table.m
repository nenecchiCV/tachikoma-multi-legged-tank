function T = multibody_param_summary_table(summaries)
%MULTIBODY_PARAM_SUMMARY_TABLE Convert compact multibody sweep summaries to a table.
if isempty(summaries)
    T = table();
    return;
end
n = numel(summaries);
rows = cell(n, 1);
for k = 1:n
    s = summaries(k);
    rows{k} = {k, s.modeEnd, s.boostExitVx, s.boostExitVz, s.boostExitTheta, ...
        s.boostExitOmega, s.liftoffVx, s.liftoffVz, s.liftoffTheta, ...
        s.liftoffOmega, s.liftoffTimeDelta, s.minClearance, s.wallPeakX, ...
        s.finishReached, s.absoluteSuccess, s.peakPowerTotal};
end
T = cell2table(vertcat(rows{:}), 'VariableNames', {'case','modeEnd', ...
    'boostExitVx','boostExitVz','boostExitTheta','boostExitOmega', ...
    'liftoffVx','liftoffVz','liftoffTheta','liftoffOmega','liftoffDt', ...
    'clearance','wallX','finish','success','peakPower'});
end
