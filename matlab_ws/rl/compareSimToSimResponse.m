function report = compareSimToSimResponse(isaacTrace, simscapeTrace, options)
%COMPARESIMTOSIMRESPONSE Record response differences between simulators.
%   Compares policy-driven trajectories from Isaac Lab and Simscape MIL for
%   the same initial state and command. Each input is a struct with fields:
%     time (Nx1), bodyPosition (Nx3), bodyEuler (Nx3), jointPosition (Nx12)
%   TIME vectors need not be identical — the Simscape trace is resampled
%   onto the Isaac timebase for comparison. The report contains per-channel
%   RMS and max differences, divergence time (first time the position
%   difference exceeds the threshold), and a pass/fail summary against the
%   tolerances. This implements the response-difference recording required
%   by issue #52.

arguments
    isaacTrace struct
    simscapeTrace struct
    options.positionToleranceRms (1, 1) double = 0.02
    options.attitudeToleranceRmsDeg (1, 1) double = 2.0
    options.jointToleranceRmsDeg (1, 1) double = 3.0
    options.divergenceThreshold (1, 1) double = 0.05
end

% resample simscape onto isaac timebase
t = isaacTrace.time(:);
nSteps = numel(t);

simPos = interp1(simscapeTrace.time, simscapeTrace.bodyPosition, t, 'linear', 'extrap');
simEuler = interp1(simscapeTrace.time, simscapeTrace.bodyEuler, t, 'linear', 'extrap');
simJoint = interp1(simscapeTrace.time, simscapeTrace.jointPosition, t, 'linear', 'extrap');

posDiff = isaacTrace.bodyPosition - simPos;
eulerDiff = isaacTrace.bodyEuler - simEuler;
jointDiff = isaacTrace.jointPosition - simJoint;

report = struct();
report.timeDuration = t(end) - t(1);
report.sampleCount = nSteps;

% per-channel analysis
report.position = struct();
report.position.rmsError = rms(posDiff, 1);
report.position.maxError = max(abs(posDiff), [], 1);
report.position.rmsNorm = rms(vecnorm(posDiff, 2, 2));
report.position.maxNorm = max(vecnorm(posDiff, 2, 2));

report.attitude = struct();
report.attitude.rmsErrorDeg = rad2deg(rms(eulerDiff, 1));
report.attitude.maxErrorDeg = rad2deg(max(abs(eulerDiff), [], 1));

report.joint = struct();
report.joint.rmsErrorDeg = rad2deg(rms(jointDiff, 1));
report.joint.maxErrorDeg = rad2deg(max(abs(jointDiff), [], 1));
report.joint.meanRmsDeg = mean(report.joint.rmsErrorDeg);

% divergence time
normErr = vecnorm(posDiff, 2, 2);
divIdx = find(normErr > options.divergenceThreshold, 1);
if isempty(divIdx)
    report.divergenceTime = inf;
    report.diverged = false;
else
    report.divergenceTime = t(divIdx) - t(1);
    report.diverged = true;
end

% pass/fail summary
report.pass = struct();
report.pass.position = all(report.position.rmsError < options.positionToleranceRms);
report.pass.attitude = all(report.attitude.rmsErrorDeg < options.attitudeToleranceRmsDeg);
report.pass.joint = report.joint.meanRmsDeg < options.jointToleranceRmsDeg;
report.pass.overall = report.pass.position && report.pass.attitude && report.pass.joint;

report.tolerances = options;

% summary text
report.summaryText = sprintf([ ...
    'sim-to-sim response comparison (%.2f s, %d samples):\n' ...
    '  position RMS: [%.4f %.4f %.4f] m (tol %.3f) — %s\n' ...
    '  attitude RMS: [%.2f %.2f %.2f] deg (tol %.1f) — %s\n' ...
    '  joint mean RMS: %.2f deg (tol %.1f) — %s\n' ...
    '  divergence: %s\n' ...
    '  overall: %s'], ...
    report.timeDuration, nSteps, ...
    report.position.rmsError, options.positionToleranceRms, passStr(report.pass.position), ...
    report.attitude.rmsErrorDeg, options.attitudeToleranceRmsDeg, passStr(report.pass.attitude), ...
    report.joint.meanRmsDeg, options.jointToleranceRmsDeg, passStr(report.pass.joint), ...
    divergenceStr(report), passStr(report.pass.overall));
end

function s = passStr(pass)
if pass
    s = 'PASS';
else
    s = 'FAIL';
end
end

function s = divergenceStr(report)
if report.diverged
    s = sprintf('diverged at %.3f s', report.divergenceTime);
else
    s = 'no divergence';
end
end
