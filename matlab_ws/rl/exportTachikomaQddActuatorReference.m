function exportTachikomaQddActuatorReference(outputDir)
%EXPORTTACHIKOMAQDDACTUATORREFERENCE Export actuator harness references.
%   The Python Isaac actuator validation uses these MATLAB-generated input
%   and output traces to verify that the ported QDD recurrence, torque-speed
%   envelope, friction loss, quantization, and command delay agree with the
%   MATLAB implementation.

if nargin < 1 || isempty(outputDir)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'validation');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

dt = 0.005;
steps = 64;
time = (0:steps - 1).' * dt;
alpha = acos(0.31 / (2.0 * 0.20));
nominal = [0, +alpha, -alpha; ...
    0, +alpha, -alpha; ...
    0, -alpha, +alpha; ...
    0, -alpha, +alpha];
nominal = reshape(nominal.', 1, 12);

logicalPos = zeros(steps, 12);
logicalVel = zeros(steps, 12);
desiredPos = zeros(steps, 12);
desiredVel = zeros(steps, 12);
feedforward = zeros(steps, 12);
for joint = 1:12
    phase = 0.17 * (joint - 1);
    logicalPos(:, joint) = nominal(joint) + 0.015 * sin(2.0 * pi * 2.0 * time + phase);
    logicalVel(:, joint) = 0.015 * 2.0 * pi * 2.0 * cos(2.0 * pi * 2.0 * time + phase);
    desiredPos(:, joint) = nominal(joint) + 0.025 * sin(2.0 * pi * 1.3 * time + 0.5 * phase);
    desiredVel(:, joint) = 0.025 * 2.0 * pi * 1.3 * cos(2.0 * pi * 1.3 * time + 0.5 * phase);
    feedforward(:, joint) = 0.15 * sin(2.0 * pi * 0.7 * time + 0.3 * phase);
end

writeTraceTable(time, logicalPos, logicalVel, desiredPos, desiredVel, feedforward, ...
    fullfile(outputDir, 'qdd_actuator_reference_inputs.csv'));

cases = struct( ...
    'name', {"baseline", "quantized", "delayed_friction_variation"}, ...
    'torqueQuantum', {[], 0.005, []}, ...
    'positionQuantum', {[], 0.001, []}, ...
    'velocityQuantum', {[], 0.01, []}, ...
    'delaySteps', {0, 0, 2}, ...
    'frictionScale', {1.0, 1.0, 1.2});
for k = 1:numel(cases)
    result = runHarness(logicalPos, logicalVel, desiredPos, desiredVel, feedforward, dt, cases(k));
    writeOutputTable(result, fullfile(outputDir, sprintf('qdd_actuator_reference_%s.csv', cases(k).name)));
end
fprintf('QDD actuator references written: %s\n', outputDir);
end

function result = runHarness(q, qd, qDes, qdDes, tauFF, dt, options)
p = qddActuatorParams('GIM8108-8');
steps = size(q, 1);
count = size(q, 2);
state = zeros(1, count);
delayLine = zeros(options.delaySteps + 1, count);
output = zeros(steps, count);
commandRaw = zeros(steps, count);
commandApplied = zeros(steps, count);
for step = 1:steps
    qMeasured = quantizeOptional(q(step, :), options.positionQuantum);
    qdMeasured = quantizeOptional(qd(step, :), options.velocityQuantum);
    command = 8.0 * (qDes(step, :) - qMeasured) + ...
        0.35 * (qdDes(step, :) - qdMeasured) + tauFF(step, :);
    commandRaw(step, :) = command;
    command = quantizeOptional(command, options.torqueQuantum);
    if options.delaySteps > 0
        delayLine = [command; delayLine(1:end - 1, :)]; %#ok<AGROW>
        command = delayLine(end, :);
    end
    commandApplied(step, :) = command;
    for joint = 1:count
        [state(joint), info] = qddActuatorStep(state(joint), command(joint), qd(step, joint), dt, p, options.frictionScale);
        output(step, joint) = info.tauOutput;
    end
end
result = struct('output', output, 'commandRaw', commandRaw, 'commandApplied', commandApplied);
end

function value = quantizeOptional(value, quantum)
if ~isempty(quantum)
    value = round(value / quantum) * quantum;
end
end

function writeTraceTable(time, q, qd, qDes, qdDes, tauFF, path)
data = [time, q, qd, qDes, qdDes, tauFF];
names = {'time'};
for prefix = ["logical_pos", "logical_vel", "desired_pos", "desired_vel", "feedforward"]
    names = appendNames(names, prefix);
end
tbl = array2table(data, 'VariableNames', names);
writetable(tbl, path);
end

function writeOutputTable(result, path)
data = result.commandRaw;
names = appendNames({}, 'command_raw');
data = [data, result.commandApplied, result.output];
names = [names, appendNames({}, 'command_applied'), appendNames({}, 'output')];
tbl = array2table(data, 'VariableNames', names);
writetable(tbl, path);
end

function names = appendNames(names, prefix)
for joint = 1:12
    names{end + 1} = sprintf('%s_%d', prefix, joint); %#ok<AGROW>
end
end
