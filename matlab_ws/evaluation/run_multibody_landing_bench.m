function [T, results] = run_multibody_landing_bench(cases, tEnd, modelName)
%RUN_MULTIBODY_LANDING_BENCH Run independently initialized planar landing cases.
%   Each case initializes the multibody body and equivalent legs at a measured
%   production liftoff state, with the controller already in FLIGHT. The bench
%   therefore tests flight leg scheduling, touchdown absorption, single-contact
%   backoff, pitch recovery, and FINISH settling without rerunning DRIVE,
%   CROUCH, or BOOST.

if nargin < 1 || isempty(cases)
    cases = multibody_landing_bench_cases();
end
if nargin < 2 || isempty(tEnd)
    tEnd = 1.8;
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
        rng(100 + k);
        simOut = sim(modelName);
        restore_multibody_initial_state(restore);
    catch err
        restore_multibody_initial_state(restore);
        rethrow(err);
    end

    result = package_landing_result(k, simOut);
    pm = evaluate_multibody_phase_metrics(result);
    result.phaseMetrics = pm;
    if k == 1
        results = repmat(result, numel(cases), 1);
    else
        results(k) = result;
    end
    rows{k} = {state.name, state.theta, state.omega, state.vx, state.vz, ...
        pm.finishReached, pm.modeEnd, pm.minClearance, pm.wallPeakFlightX, ...
        pm.landing.theta, pm.landing.omega, result.summary.pitchEnd, ...
        result.summary.bodyHeightEnd};
end

T = cell2table(vertcat(rows{:}), 'VariableNames', { ...
    'case','theta0','omega0','vx0','vz0','finish','modeEnd', ...
    'minClearance','wallFlightX','landingTheta','landingOmega', ...
    'pitchEnd','heightEnd'});
disp(T);
end

function result = package_landing_result(caseIndex, simOut)
measurement = simOut.yout.get(1).Values;
mode = simOut.yout.get(2).Values;
sens = simOut.yout.get(3).Values;
z = simOut.yout.get(4).Values;
raw = squeeze(sens.Data);
result = struct();
result.seed = 100 + caseIndex;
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
    'bodyHeightEnd', raw(3, end), ...
    'bodyXEnd', raw(1, end), ...
    'pitchEnd', raw(5, end), ...
    'maxStepContactX', max([abs(raw(28, :)), abs(raw(34, :))]), ...
    'maxStepContactZ', max([abs(raw(29, :)), abs(raw(35, :))]) ...
    );
end
