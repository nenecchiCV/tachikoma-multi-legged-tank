function est = slUnpackWalkingEstimator(v)
%SLUNPACKWALKINGESTIMATOR Inverse of slPackWalkingEstimator.
%   Constant parameters (noise sigmas, contact fusion tuning, skeleton) are
%   reconstructed from defaults; the packed dynamic state overwrites them.

est = initWalkingEstimator();
est.odometer.position = v(1:3);
est.odometer.velocity = v(4:6);
est.odometer.euler = v(7:9);
est.odometer.gyroBias = v(10:12);
est.odometer.accelBias = v(13:15);
est.odometer.footWorld = reshape(v(16:27), 4, 3);
est.odometer.covariance = reshape(v(28:468), 21, 21);
est.odometer.time = v(469);
est.contactFusion.logOdds = v(470:473);
est.contactFusion.binaryContact = logical(v(474:477));
est.contactProbability = v(478:481);
est.contactBinary = logical(v(482:485));
est.time = v(486);
end
