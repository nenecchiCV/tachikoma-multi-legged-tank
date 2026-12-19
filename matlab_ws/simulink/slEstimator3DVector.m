function estNextVec = slEstimator3DVector(in)
%SLESTIMATOR3DVECTOR Vector-input wrapper for the sensor-only 3-D estimator.

estVec = in(1:105);
measVec = in(106:151);
p = tachikoma3DParams();
est = slUnpackFrameEstimator3D(estVec);
meas = slUnpackFrameMeasurement3D(measVec);
estNext = updateFrameEstimator3D(est, meas, 0.0005, p);
estNextVec = slPackFrameEstimator3D(estNext);
end
