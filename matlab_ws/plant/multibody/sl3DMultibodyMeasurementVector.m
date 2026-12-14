function y = sl3DMultibodyMeasurementVector(in)
%SL3DMULTIBODYMEASUREMENTVECTOR Simulink wrapper for 3-D measurement conversion.
%   in = [sens(181); time]. Output is the 46-element packed measurement vector.
persistent lastStepIndex stepPeriod

v = in(1:end-1);
t = in(end);
meas = multibody3DMeasurement(v, t);

if isempty(stepPeriod)
    p = tachikoma3DParams();
    stepPeriod = 1 / p.stepSensorRate;
end
if isempty(lastStepIndex) || t == 0
    lastStepIndex = -1;
end

stepIndex = floor(t / stepPeriod + 1e-9);
if stepIndex == lastStepIndex
    meas.stepValid = false;
    meas.stepDistance = inf;
    meas.stepHeight = 0.0;
else
    lastStepIndex = stepIndex;
end

y = slPackFrameMeasurement3D(meas);
end
