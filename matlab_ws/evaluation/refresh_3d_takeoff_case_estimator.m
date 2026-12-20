function state = refresh_3d_takeoff_case_estimator(state)
%REFRESH_3D_TAKEOFF_CASE_ESTIMATOR Rebuild dependent takeoff-case estimator fields.
%   The helper keeps a synthetically modified BOOST-entry case internally
%   consistent after body or joint states are perturbed for sensitivity tests.

p3 = tachikoma3DParams();
g = p3.skeleton.geometry;
est = slUnpackFrameEstimator3D(state.estVector);
est.position = [state.x; state.y; state.z - g.wheelRadius];
est.velocity = [state.vx; state.vy; state.vz];
est.euler = state.euler;
est.omega = state.bodyOmega;
est.jointPosition = state.jointPosition;
est.jointVelocity = state.jointVelocity;
est.jointPositionFiltered = state.jointPosition;
est.jointVelocityFiltered = state.jointVelocity;
legNow = jointToLeg3D(state.jointPosition, state.jointVelocity, g.thighLength);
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
est.meanLen = mean(est.legLen);
est.meanLenRate = mean(est.legLenRate);
est.stepDist = p3.stepX - (state.x + p3.stepSensorX);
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
state.quaternion = rotationMatrixToQuaternion3D(eulerToRotationMatrix3D(state.euler));
state.estVector = slPackFrameEstimator3D(est);
end
