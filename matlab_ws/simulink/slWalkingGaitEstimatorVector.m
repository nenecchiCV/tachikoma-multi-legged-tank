function estNextVec = slWalkingGaitEstimatorVector(in)
%SLWALKINGGAITESTIMATORVECTOR Walking estimator wrapper with gait feedback.
%   in = [estVec(486); measVec(46); gaitInfo(16)]. Unlike the standing
%   variant slWalkingEstimatorVector, the contact fusion receives the actual
%   gait schedule of the walking planner, fed back from the controller
%   through a unit delay so the loop stays algebraic-free. gaitInfo =
%   [scheduledContact(4); swingProgress(4); timeToSwingEnd(4);
%   timeToSwingStart(4)]. Runs at the harness discrete rate.

estVec = in(1:486);
measVec = in(487:532);
gaitVec = in(533:548);
est = slUnpackWalkingEstimator(estVec);
meas = slUnpackFrameMeasurement3D(measVec);
gaitInfo = struct('scheduledContact', logical(gaitVec(1:4)), ...
    'swingProgress', gaitVec(5:8), 'timeToSwingEnd', gaitVec(9:12), ...
    'timeToSwingStart', gaitVec(13:16));
[estNext, ~] = updateWalkingEstimator(est, meas, gaitInfo, 0.001);
estNextVec = slPackWalkingEstimator(estNext);
end
