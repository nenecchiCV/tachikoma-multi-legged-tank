function v = slPackFrameEstimator3D(est)
%SLPACKFRAMEESTIMATOR3D Pack the persistent and derived estimator state.

v = zeros(105, 1);
v(1:3) = est.position;
v(4:6) = est.velocity;
v(7:9) = est.euler;
v(10:12) = est.omega;
v(13:15) = est.biasA;
v(16:18) = est.biasG;
v(19) = est.calibTime;
v(20) = double(est.calibrated);
v(21:32) = reshape(est.jointPositionFiltered, [], 1);
v(33:44) = reshape(est.jointVelocityFiltered, [], 1);
v(45:48) = double(est.contact);
v(49:52) = est.contactOnTime;
v(53:56) = est.contactOffTime;
v(57) = est.airTime;
v(58) = est.stepDist;
if ~isfinite(v(58))
    v(58) = 999999.0;
end
v(59) = est.stepHeight;
v(60) = est.stepX;
if ~isfinite(v(60))
    v(60) = 999998.0;
end
v(61) = est.stepConfidence;
v(62) = double(est.stepKnown);
v(63) = est.meanLen;
v(64) = est.meanLenRate;
v(65) = double(est.anyContact);
v(66) = double(est.allContacts);
v(67:68) = double(est.pairContact);
v(69) = double(est.bothContactPairs);
v(70) = est.heightResidual;
v(71) = est.rollResidual;
v(72) = est.pitchResidual;
v(73:75) = est.velocityResidual;
v(76:79) = est.legLen;
v(80:83) = est.legLenRate;
v(84:87) = est.legForward;
v(88:91) = est.legForwardRate;
v(92:95) = est.legLateral;
v(96:99) = est.legLateralRate;
v(100:103) = est.footNormalForceFiltered;
v(104) = est.massScaleEstimate;
v(105) = est.massEstimateConfidence;
end
