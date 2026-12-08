function est = slUnpackFrameEstimator(v)
%SLUNPACKFRAMEESTIMATOR Unpack a numeric estimator state vector.

est = struct();
est.x = v(1);
est.z = v(2);
est.theta = v(3);
est.vx = v(4);
est.vz = v(5);
est.omega = v(6);
est.biasA = v(7:8);
est.biasG = v(9);
est.calibTime = v(10);
est.calibrated = logical(v(11));
est.len = v(12:13);
est.ang = v(14:15);
est.lenRate = v(16:17);
est.angRate = v(18:19);
est.relX = v(20:21);
est.relVX = v(22:23);
est.contact = logical(v(24:25));
est.contactOnTime = v(26:27);
est.contactOffTime = v(28:29);
est.airTime = v(30);
est.stepDist = v(31);
if est.stepDist >= 999999.0
    est.stepDist = inf;
end
est.stepHeight = v(32);
est.stepX = v(33);
if est.stepX >= 999998.0
    est.stepX = NaN;
end
est.stepConfidence = v(34);
est.stepKnown = logical(v(35));
est.meanLen = v(36);
est.meanLenRate = v(37);
est.bothContacts = logical(v(38));
est.anyContact = logical(v(39));
est.zResidual = v(40);
est.thetaResidual = v(41);
end
