function est = initWalkingEstimator(options)
%INITWALKINGESTIMATOR Walking-mode estimation layer state.
%   Composes the Stage 1 sensor-only base estimator with the walking
%   additions of issue #49: Bloesch-style legged odometry (stance feet in the
%   filter state), probabilistic contact fusion with early/late events, and
%   the local support-plane estimate. All inputs stay on the estimator side
%   of the signal-separation boundary: IMU, encoders, contact loads, and the
%   gait schedule — never plant truth.

arguments
    options.skeleton struct = tachikomaSkeletonParams()
    options.ekfOptions struct = struct()
    options.contactOptions struct = struct()
end

est = struct();
est.base = [];
ekfPairs = structToPairs(options.ekfOptions);
est.odometer = initWalkingOdometerEKF(ekfPairs{:});
cpPairs = structToPairs(options.contactOptions);
est.contactFusion = initContactProbability(cpPairs{:});
est.contactProbability = ones(4, 1);
est.contactBinary = true(4, 1);
est.earlyContactEvents = zeros(0, 2);
est.lateContactEvents = zeros(0, 2);
est.terrainPlane = struct('valid', false, 'normal', [0.0; 0.0; 1.0], ...
    'offset', 0.0, 'inclinationDeg', 0.0, 'residualRms', 0.0, 'footCount', 0, 'meanHeight', 0.0);
est.time = 0.0;
end

function pairs = structToPairs(s)
pairs = {};
names = fieldnames(s);
for k = 1:numel(names)
    pairs = [pairs, {names{k}, s.(names{k})}]; %#ok<AGROW>
end
end
