function est = slUnpackFrameEstimator3D(v)
%SLUNPACKFRAMEESTIMATOR3D Unpack the 105-element 3-D estimator vector.

est = struct();
est.position = v(1:3);
est.velocity = v(4:6);
est.euler = v(7:9);
est.omega = v(10:12);
est.biasA = v(13:15);
est.biasG = v(16:18);
est.calibTime = v(19);
est.calibrated = logical(v(20));
est.jointPositionFiltered = reshape(v(21:32), 4, 3);
est.jointVelocityFiltered = reshape(v(33:44), 4, 3);
est.jointPosition = est.jointPositionFiltered;
est.jointVelocity = est.jointVelocityFiltered;
est.contact = logical(v(45:48));
est.contactOnTime = v(49:52);
est.contactOffTime = v(53:56);
est.airTime = v(57);
est.stepDist = v(58);
if est.stepDist >= 999999.0
    est.stepDist = inf;
end
est.stepHeight = v(59);
est.stepX = v(60);
if est.stepX >= 999998.0
    est.stepX = NaN;
end
est.stepConfidence = v(61);
est.stepKnown = logical(v(62));
est.meanLen = v(63);
est.meanLenRate = v(64);
est.anyContact = logical(v(65));
est.allContacts = logical(v(66));
est.pairContact = logical(v(67:68));
est.bothContactPairs = logical(v(69));
est.heightResidual = v(70);
est.rollResidual = v(71);
est.pitchResidual = v(72);
est.velocityResidual = v(73:75);
est.legLen = v(76:79);
est.legLenRate = v(80:83);
est.legForward = v(84:87);
est.legForwardRate = v(88:91);
est.legLateral = v(92:95);
est.legLateralRate = v(96:99);
if numel(v) >= 105
    est.footNormalForceFiltered = v(100:103);
    est.massScaleEstimate = v(104);
    est.massEstimateConfidence = v(105);
else
    est.footNormalForceFiltered = zeros(4, 1);
    est.massScaleEstimate = 1.0;
    est.massEstimateConfidence = 0.0;
end

est.x = est.position(1);
est.y = est.position(2);
est.z = est.position(3);
est.vx = est.velocity(1);
est.vy = est.velocity(2);
est.vz = est.velocity(3);
est.roll = est.euler(1);
est.pitch = est.euler(2);
est.yaw = est.euler(3);
est.rotationMatrix = eulerToRotationMatrix3D(est.euler);
cosPitch = max(cos(est.pitch), 0.2);
est.yawRate = (sin(est.roll) * est.omega(2) + cos(est.roll) * est.omega(3)) / cosPitch;
est.pitchRate = -cos(est.roll) * est.omega(2) + sin(est.roll) * est.omega(3);
est.rollRate = est.omega(1) - sin(est.pitch) * est.yawRate;
est.legRel = zeros(4, 3);
est.legRelVel = zeros(4, 3);
est.forwardAngle = zeros(4, 1);
est.lateralAngle = zeros(4, 1);
end
