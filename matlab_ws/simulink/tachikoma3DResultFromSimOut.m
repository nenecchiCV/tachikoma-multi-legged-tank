function result = tachikoma3DResultFromSimOut(simOut, seed, scenario)
%TACHIKOMA3DRESULTFROMSIMOUT Convert logged simulation output to result form.
%   The z bus remains evaluation-only truth; measurement and controller logs
%   are the same sensor-only signals used by the direct harness.

if nargin < 2 || isempty(seed), seed = 1; end
if nargin < 3 || isempty(scenario), scenario = struct(); end

measurement = simOut.yout.get(1).Values;
mode = simOut.yout.get(2).Values;
sens = simOut.yout.get(3).Values;
z = simOut.yout.get(4).Values;
raw = squeeze(sens.Data);
result = struct();
result.seed = seed;
result.scenario = scenario;
if isfield(scenario, 'scenarioVariables')
    result.scenarioVariables = scenario.scenarioVariables;
else
    result.scenarioVariables = tachikomaScenarioVariables(scenario, seed);
end
result.time = sens.Time(:).';
result.measurement = measurement;
result.mode = mode;
result.sensRaw = raw;
result.truthBus = z;
if simOut.yout.numElements >= 6
    result.estState = simOut.yout.get(5).Values;
    result.ctrlOut = simOut.yout.get(6).Values;
end
if simOut.yout.numElements >= 7
    result.supervisorMode = simOut.yout.get(7).Values;
end
% sens body position channels are simulation coordinates x-forward/y-up/z-right.
result.summary = struct( ...
    'modeEnd', round(mode.Data(end)), ...
    'bodyXEnd', raw(16,end), ...
    'bodyHeightEnd', raw(17,end), ...
    'bodyLateralEnd', raw(18,end) ...
);
result.phaseMetrics = evaluate_3d_phase_metrics(result);
end
