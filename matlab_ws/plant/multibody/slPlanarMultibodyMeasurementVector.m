function y = slPlanarMultibodyMeasurementVector(in)
%SLPLANARMULTIBODYMEASUREMENTVECTOR Simulink wrapper for measurement conversion.
%   in = [sens(W); time]. Output is the 21-element packed frame measurement.
persistent lastStepIndex stepPeriod

v = in(1:end-1);
t = in(end);
meas = planarMultibodyMeasurement(v, t);

if isempty(stepPeriod)
    p = tachikomaFrameParams();
    stepPeriod = 1 / p.stepSensorRate;
end
if isempty(lastStepIndex) || t == 0
    lastStepIndex = -1;
end

% The forward sensor is a sparse 50 Hz measurement in the reduced-order
% sensor model. Because the multibody plant uses a variable-step solver,
% emit a sample when the solver first crosses each sensor period rather
% than treating every integration output as a new measurement.
stepIndex = floor(t / stepPeriod + 1e-9);
if stepIndex == lastStepIndex
    meas.stepValid = false;
    meas.stepDist = inf;
    meas.stepHeight = 0.0;
else
    lastStepIndex = stepIndex;
end

y = slPackFrameMeasurement(meas);
end
