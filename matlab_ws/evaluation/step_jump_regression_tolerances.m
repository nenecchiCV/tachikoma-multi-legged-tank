function tol = step_jump_regression_tolerances()
%STEP_JUMP_REGRESSION_TOLERANCES Model-to-model regression tolerances.
tol = struct( ...
    'eventTimeAbs', 0.05, ...       % s; one BOOST/FLIGHT control-scale interval
    'maxBodyHeightRel', 0.10, ...   % 10 percent; bounded by target clearance margin
    'clearanceMarginMinDelta', 0.0, ... % successor shall not reduce reference clearance
    'clearanceMarginAbs', 0.010, ... % m; same as success criterion
    'wallPeakAbs', 150.0, ...       % N; existing wall-load design screen
    'peakPowerRel', 0.15, ...       % model-discretization allowance
    'rmseZAbs', 0.05, ...           % m; existing estimator screen
    'signalMaxAbsDefault', 1e-12);  % bit-identical MIL implementations
end
