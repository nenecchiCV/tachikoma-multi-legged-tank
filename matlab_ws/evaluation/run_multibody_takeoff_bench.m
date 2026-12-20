function [T, results] = run_multibody_takeoff_bench(cases, tEnd, modelName)
%RUN_MULTIBODY_TAKEOFF_BENCH Run independently initialized CROUCH-exit boost cases.
%   Each case starts at the measured CROUCH-to-BOOST transition with the
%   production controller already in BOOST. The downstream step cannot affect
%   the causal takeoff interval, so these cases are equivalent to the required
%   flat-ground CROUCH->BOOST->FLIGHT bench while removing DRIVE/CROUCH tuning
%   from the takeoff evaluation.

if nargin < 1 || isempty(cases)
    cases = multibody_takeoff_bench_cases();
end
if nargin < 2 || isempty(tEnd)
    tEnd = 0.28;
end
if nargin < 3 || isempty(modelName)
    modelName = 'tachikoma_multibody_closed_loop';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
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
    restore = configure_multibody_initial_state(state, modelName);
    try
        set_param(modelName, 'StopTime', num2str(tEnd, 15));
        rng(state.seed);
        simOut = sim(modelName);
        restore_multibody_initial_state(restore);
    catch err
        restore_multibody_initial_state(restore);
        rethrow(err);
    end

    result = package_takeoff_result(state, simOut);
    pm = evaluate_multibody_phase_metrics(result);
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
        pm.liftoff.vz, pm.liftoff.theta, pm.liftoff.omega, ...
        pm.liftoffTimeDelta, vxPass, vzPass, thetaPass, omegaPass, rigidPass, ...
        pm.minClearance, pm.wallPeakFlightX};
end

T = cell2table(vertcat(rows{:}), 'VariableNames', { ...
    'seed','liftoffTime','liftoffX','vx','vz','theta','omega','liftoffDt', ...
    'vxPass','vzPass','thetaPass','omegaPass','rigidSpecPass', ...
    'crossingClearance','wallFlightX'});
disp(T);
end

function result = package_takeoff_result(state, simOut)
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
    result.uCmd = simOut.yout.get(6).Values;
end
result.summary = struct( ...
    'modeEnd', round(mode.Data(end)), ...
    'bodyHeightEnd', raw(3,end), ...
    'bodyXEnd', raw(1,end), ...
    'pitchEnd', raw(5,end));
end
