function v = slPackWalkingEstimator(est)
%SLPACKWALKINGESTIMATOR Pack the walking estimation layer state (486 wide).
%   Only true state is packed; constant filter parameters are reconstructed
%   from their defaults by slUnpackWalkingEstimator. Variable-length contact
%   event logs are not part of the fixed-width harness state and are dropped
%   here (the script benches keep them in the full struct).

v = zeros(486, 1);
v(1:3) = est.odometer.position;
v(4:6) = est.odometer.velocity;
v(7:9) = est.odometer.euler;
v(10:12) = est.odometer.gyroBias;
v(13:15) = est.odometer.accelBias;
v(16:27) = reshape(est.odometer.footWorld, 12, 1);
v(28:468) = reshape(est.odometer.covariance, 441, 1);
v(469) = est.odometer.time;
v(470:473) = est.contactFusion.logOdds;
v(474:477) = double(est.contactFusion.binaryContact);
v(478:481) = est.contactProbability;
v(482:485) = double(est.contactBinary);
v(486) = est.time;
end
