function y = sl3DMultibodyMeasurementVector(in)
%SL3DMULTIBODYMEASUREMENTVECTOR Simulink wrapper for 3-D measurement conversion.
%   in = [sens(181); time] for the production harness, optionally followed
%   by scenario values [enable; stepX; stepHeight; noiseSeed; reserved(4)].
%   Output is the 46-element packed measurement vector.
persistent lastStepIndex stepPeriod seededValue lastSampleTime

v = in(1:181);
t = in(182);
scenario = zeros(8, 1);
if numel(in) >= 190
    scenario = in(183:190);
end
p = tachikoma3DParams();
if scenario(1) ~= 0
    if scenario(2) > 0
        p.stepX = scenario(2);
    end
    if scenario(3) > 0
        p.stepHeight = scenario(3);
    end
    seed = round(scenario(4));
    if seed > 0
        if t == 0 && (isempty(lastSampleTime) || lastSampleTime > 0 || ...
                isempty(seededValue) || seededValue ~= seed)
            rng(seed, 'twister');
            seededValue = seed;
        end
    end
end
lastSampleTime = t;
meas = multibody3DMeasurement(v, t, p);

if isempty(stepPeriod)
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
