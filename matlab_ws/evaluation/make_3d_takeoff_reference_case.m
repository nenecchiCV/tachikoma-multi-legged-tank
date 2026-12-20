function state = make_3d_takeoff_reference_case(seed)
%MAKE_3D_TAKEOFF_REFERENCE_CASE Planar-equivalent BOOST-entry reference state.
%   The seed-1 planar multibody boost-entry state is mapped to symmetric
%   left/right 3-D legs. This is a controlled plant/controller comparison
%   case: it removes upstream 3-D DRIVE/CROUCH differences while preserving
%   the production-representative planar crouch-exit geometry and velocities.

if nargin < 1 || isempty(seed)
    seed = 1;
end
if seed ~= 1
    error('make_3d_takeoff_reference_case:unsupportedSeed', ...
        'Only the seed-1 planar reference mapping is currently defined.');
end

p3 = tachikoma3DParams();
g = p3.skeleton.geometry;
linkLength = g.thighLength;

% Planar multibody seed-1 production boost-entry values.
state = struct();
state.seed = seed;
state.name = 'planarReferenceSeed1';
state.captureTime = 0.0;
state.x = 2.48104214;
state.y = 0.0;
state.z = 0.293615985;
state.vx = 0.932809411;
state.vy = 0.0;
state.vz = -0.276602591;
theta = 0.113749324;
pitchRate = -1.36689624;
state.euler = [0.0; theta; 0.0];
state.quaternion = rotationMatrixToQuaternion3D(eulerToRotationMatrix3D(state.euler));
state.bodyOmega = [0.0; -pitchRate; 0.0];

lenPair = [0.285816303; 0.246272523];
angPair = [-0.096325429; -0.166160511];
lenRatePair = [-0.523958952; -0.015724293];
angRatePair = [-0.399652061; -0.120622083];
wheelPair = [-11.7306197; -17.4365327];

state.jointPosition = zeros(4, 3);
state.jointVelocity = zeros(4, 3);
state.wheelRate = zeros(4, 1);
rows = {[1, 2], [3, 4]};
elbow = [1, -1];
for pair = 1:2
    len = lenPair(pair);
    ang = angPair(pair);
    lenRate = lenRatePair(pair);
    angRate = angRatePair(pair);
    x = len * sin(ang);
    z = -len * cos(ang);
    q = legInverseKinematics3D([x, 0.0, z], linkLength, elbow(pair));
    xd = lenRate * sin(ang) + len * angRate * cos(ang);
    zd = -lenRate * cos(ang) + len * angRate * sin(ang);
    leg = jointToLeg3D(q, zeros(1, 3), linkLength);
    qd = (leg.jacobian(:, :, 1) \ [xd; 0.0; zd]).';
    for legIndex = rows{pair}
        state.jointPosition(legIndex, :) = q;
        state.jointVelocity(legIndex, :) = qd;
        state.wheelRate(legIndex) = wheelPair(pair);
    end
end

% Planar actuator states are per physical actuator; duplicate them into the
% independent left/right legs. Columns are roll/hipPitch/knee/wheel.
frontHip = -2.31275308;
rearHip = 3.51153887;
frontKnee = 1.74829604;
rearKnee = -3.64796726;
frontWheel = 0.0552420465;
rearWheel = 0.0324183946;
state.actuatorTorque = [ ...
    0, frontHip, frontKnee, frontWheel; ...
    0, frontHip, frontKnee, frontWheel; ...
    0, rearHip, rearKnee, rearWheel; ...
    0, rearHip, rearKnee, rearWheel];

% Construct a consistent estimator state rather than reusing filters from an
% incompatible integrated 3-D state.
est = initFrameEstimator3D(p3);
est.position = [state.x; state.y; state.z - g.wheelRadius];
est.velocity = [state.vx; state.vy; state.vz];
est.euler = state.euler;
est.omega = state.bodyOmega;
est.calibTime = 1.0;
est.calibrated = true;
est.jointPosition = state.jointPosition;
est.jointVelocity = state.jointVelocity;
est.jointPositionFiltered = state.jointPosition;
est.jointVelocityFiltered = state.jointVelocity;
legNow = jointToLeg3D(state.jointPosition, state.jointVelocity, linkLength);
est.legRel = legNow.position + g.hipPositions;
est.legRelVel = legNow.velocity;
est.legForward = legNow.position(:, 1);
est.legForwardRate = legNow.velocity(:, 1);
est.legLateral = legNow.position(:, 2);
est.legLateralRate = legNow.velocity(:, 2);
est.legLen = legNow.length;
est.legLenRate = legNow.lengthRate;
est.forwardAngle = legNow.forwardAngle;
est.lateralAngle = legNow.lateralAngle;
est.contact = true(4, 1);
est.contactOnTime = zeros(4, 1);
est.contactOffTime = zeros(4, 1);
est.airTime = 0.0;
est.meanLen = mean(est.legLen);
est.meanLenRate = mean(est.legLenRate);
est.anyContact = true;
est.allContacts = true;
est.pairContact = [true; true];
est.bothContactPairs = true;
est.stepX = p3.stepX;
est.stepDist = p3.stepX - (state.x + p3.stepSensorX);
est.stepHeight = p3.stepHeight;
est.stepConfidence = 3;
est.stepKnown = true;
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
state.estVector = slPackFrameEstimator3D(est);

cp = tachikomaController4LegParams('multibody');
ctrl = initFrameController(cp);
ctrl.mode = cp.modeBoost;
ctrl.tMode = 0.0;
ctrl.zGround = 0.0;
ctrl.zRef = cp.zCrouch;
ctrl.vDes = cp.vJump;
ctrl.thetaRef = cp.boostPitchTarget;
ctrl.wheelInt = 0.0;
ctrl4Leg = initFrameController4Leg(cp);
ctrl4Leg.planar = ctrl;
ctrl4Leg.mode = ctrl.mode;
ctrl4Leg.tMode = ctrl.tMode;
state.ctrlVector = slPackFrameController4Leg(ctrl4Leg);
end
