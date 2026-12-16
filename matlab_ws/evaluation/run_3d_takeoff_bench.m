function [T, results] = run_3d_takeoff_bench(cases, tEnd, modelName)
%RUN_3D_TAKEOFF_BENCH Run independently initialized 4-leg BOOST cases.
%   Cases normally come from extract_3d_takeoff_case(). Each starts with the
%   production controller already in BOOST, isolating CROUCH-exit takeoff
%   dynamics from the upstream DRIVE/CROUCH phases.

if nargin < 2 || isempty(tEnd)
    tEnd = 0.28;
end
if nargin < 3 || isempty(modelName)
    modelName = 'tachikoma_3d_mb_closed_loop';
end
if nargin < 1 || isempty(cases)
    error('run_3d_takeoff_bench:noCases', ...
        'Provide cases from extract_3d_takeoff_case or a case construction script.');
end

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end
defineTachikomaBuses();
if ~bdIsLoaded(modelName)
    load_system(fullfile(rootDir, 'simulink', [modelName '.slx']));
end

results = struct();
rows = cell(numel(cases), 1);
for k = 1:numel(cases)
    state = cases(k);
    restore = configure_3d_multibody_initial_state(state, modelName);
    try
        set_param(modelName, 'StopTime', num2str(tEnd, 15));
        rng(state.seed);
        simOut = sim(modelName);
        restore_multibody_initial_state(restore);
    catch err
        restore_multibody_initial_state(restore);
        rethrow(err);
    end

    result = package_3d_takeoff_result(state, simOut);
    pm = evaluate_3d_phase_metrics(result);
    result.phaseMetrics = pm;
    if k == 1
        results = repmat(result, numel(cases), 1);
    else
        results(k) = result;
    end

    vxPass = pm.liftoff.vx >= 0.9 && pm.liftoff.vx <= 1.2;
    vzPass = pm.liftoff.vz >= 3.3;
    thetaPass = abs(pm.liftoff.theta) <= 0.1;
    omegaPass = abs(pm.liftoff.omega) <= 0.5;
    rigidPass = vxPass && vzPass && thetaPass && omegaPass;
    rows{k} = {state.seed, pm.liftoff.time, pm.liftoff.x, pm.liftoff.vx, ...
        pm.liftoff.vz, pm.liftoff.theta, pm.liftoff.omega, rad2deg(pm.liftoff.roll), ...
        rad2deg(pm.liftoff.yaw), vxPass, vzPass, thetaPass, omegaPass, rigidPass, ...
        pm.minClearance, pm.wallPeakFlightX};
end

T = cell2table(vertcat(rows{:}), 'VariableNames', { ...
    'seed','liftoffTime','liftoffX','vx','vz','theta','omega','rollDeg','yawDeg', ...
    'vxPass','vzPass','thetaPass','omegaPass','rigidSpecPass', ...
    'crossingClearance','wallFlightX'});
disp(T);
end

function result = package_3d_takeoff_result(state, simOut)
measurement = simOut.yout.get(1).Values;
mode = simOut.yout.get(2).Values;
sens = simOut.yout.get(3).Values;
z = simOut.yout.get(4).Values;
raw = squeeze(sens.Data);
result = struct();
result.seed = state.seed;
result.time = sens.Time(:).';
result.measurement = measurement;
result.mode = mode;
result.sensRaw = raw;
result.truthBus = z;
if simOut.yout.numElements >= 6
    result.estState = simOut.yout.get(5).Values;
    result.ctrlOut = simOut.yout.get(6).Values;
end
result.summary = struct( ...
    'modeEnd', round(mode.Data(end)), ...
    'bodyXEnd', raw(16, end), ...
    'bodyHeightEnd', raw(17, end));
end
