function estNextVec = slWalkingEstimatorVector(in)
%SLWALKINGESTIMATORVECTOR Vector-input wrapper for the walking estimator.
%   in = [estVec(486); measVec(46)]. The gait schedule of the standing task
%   is permanent four-leg stance, so the contact fusion receives the fixed
%   all-stance gait information. Runs at the 0.5 ms harness rate.

estVec = in(1:486);
measVec = in(487:532);
est = slUnpackWalkingEstimator(estVec);
meas = slUnpackFrameMeasurement3D(measVec);
gaitInfo = struct('scheduledContact', true(4, 1), 'swingProgress', zeros(4, 1), ...
    'timeToSwingEnd', zeros(4, 1));
[estNext, ~] = updateWalkingEstimator(est, meas, gaitInfo, 0.0005);
estNextVec = slPackWalkingEstimator(estNext);
end
