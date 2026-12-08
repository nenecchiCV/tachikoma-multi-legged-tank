function v = slPackFrameEstimator(est)
%SLPACKFRAMEESTIMATOR Pack estimator state into a numeric vector.

v = zeros(41, 1);
v(1) = est.x;
v(2) = est.z;
v(3) = est.theta;
v(4) = est.vx;
v(5) = est.vz;
v(6) = est.omega;
v(7:8) = est.biasA;
v(9) = est.biasG;
v(10) = est.calibTime;
v(11) = double(est.calibrated);
v(12:13) = est.len;
v(14:15) = est.ang;
v(16:17) = est.lenRate;
v(18:19) = est.angRate;
v(20:21) = est.relX;
v(22:23) = est.relVX;
v(24:25) = double(est.contact);
v(26:27) = est.contactOnTime;
v(28:29) = est.contactOffTime;
v(30) = est.airTime;
v(31) = est.stepDist;
if ~isfinite(v(31))
    v(31) = 999999.0; % finite sentinel for Inf
end
v(32) = est.stepHeight;
v(33) = est.stepX;
if ~isfinite(v(33))
    v(33) = 999998.0; % finite sentinel for NaN/uninitialized
end
v(34) = est.stepConfidence;
v(35) = double(est.stepKnown);
v(36) = est.meanLen;
v(37) = est.meanLenRate;
v(38) = double(est.bothContacts);
v(39) = double(est.anyContact);
v(40) = est.zResidual;
v(41) = est.thetaResidual;
end
