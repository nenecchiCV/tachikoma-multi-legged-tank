function estNextVec = slEstimatorVector(in)
%SLESTIMATORVECTOR Vector-input wrapper for the sensor-only estimator.

estVec = in(1:41);
measVec = in(42:62);
p = tachikomaFrameParams();
est = slUnpackFrameEstimator(estVec);
meas = slUnpackFrameMeasurement(measVec);
estNext = updateFrameEstimator(est, meas, 0.0005, p);
estNextVec = slPackFrameEstimator(estNext);
end
