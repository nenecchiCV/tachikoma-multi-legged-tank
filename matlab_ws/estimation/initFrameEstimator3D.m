function est = initFrameEstimator3D(p)
%INITFRAMEESTIMATOR3D Initialize the sensor-only 4-leg 3-D state estimator.
%   z uses the planar-estimator convention: hip-frame height above the wheel
%   contact surface. The physical wheel-center/body height is larger by one
%   wheel radius.

if nargin < 1 || isempty(p)
    p = tachikoma3DParams();
end
g = p.skeleton.geometry;

est = struct();
est.position = [0.0; 0.0; g.legRadialNominal];
est.velocity = zeros(3, 1);
est.euler = zeros(3, 1);
est.omega = zeros(3, 1);

est.biasA = zeros(3, 1);
est.biasG = zeros(3, 1);
est.calibTime = 0.0;
est.calibrated = false;

est.jointPosition = nominalJointPositions3D(p.skeleton);
est.jointVelocity = zeros(4, 3);
est.jointPositionFiltered = est.jointPosition;
est.jointVelocityFiltered = est.jointVelocity;
est.legRel = zeros(4, 3);
est.legRelVel = zeros(4, 3);
est.legForward = zeros(4, 1);
est.legForwardRate = zeros(4, 1);
est.legLateral = zeros(4, 1);
est.legLateralRate = zeros(4, 1);
est.legLen = repmat(g.legRadialNominal, 4, 1);
est.legLenRate = zeros(4, 1);
est.forwardAngle = zeros(4, 1);
est.lateralAngle = zeros(4, 1);

est.contact = true(4, 1);
est.contactOnTime = zeros(4, 1);
est.contactOffTime = zeros(4, 1);
est.airTime = 0.0;
est.stepDist = inf;
est.stepHeight = 0.0;
est.stepX = NaN;
est.stepConfidence = 0;
est.stepKnown = false;

est.meanLen = g.legRadialNominal;
est.meanLenRate = 0.0;
est.anyContact = true;
est.allContacts = true;
est.pairContact = [true; true];
est.bothContactPairs = true;
est.heightResidual = 0.0;
est.rollResidual = 0.0;
est.pitchResidual = 0.0;
est.velocityResidual = zeros(3, 1);

est.footNormalForceFiltered = repmat(p.skeleton.massFrame * p.g / 4, 4, 1);
est.massScaleEstimate = 1.0;
est.massEstimateConfidence = 0.0;

est.x = est.position(1);
est.y = est.position(2);
est.z = est.position(3);
est.vx = 0.0;
est.vy = 0.0;
est.vz = 0.0;
est.roll = 0.0;
est.pitch = 0.0;
est.yaw = 0.0;
est.rollRate = 0.0;
est.pitchRate = 0.0;
est.yawRate = 0.0;
est.rotationMatrix = eulerToRotationMatrix3D(est.euler);
end
