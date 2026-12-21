function [ekf, info] = updateWalkingOdometerEKF(ekf, meas, dt)
%UPDATEWALKINGODOMETEREKF One predict/update cycle of the legged odometry EKF.
%   MEAS fields: imuAccel/imuGyro (3, bias-corrected outside), jointPosition
%   (4x3 encoder rows in the jointToLeg3D convention), contactProbability
%   (4x1). Prediction integrates the IMU strapdown. The update uses the
%   encoder-derived body-frame foot position as the measurement:
%       z_i = R^T (f_i - p) + noise
%   with f_i the filter foot state in the world and p/R the body pose, so
%   every leg constrains the body pose relative to its own foot while the
%   contact-probability-weighted noise lets anchored feet dominate
%   (Bloesch 2012). Feet out of contact receive inflated process noise so
%   their states re-sync to the swinging leg instead of anchoring the body
%   wrongly. Error-state convention: dx = truth - estimate, attitude error a
%   world-frame small angle with R_true = (I + [dth]x) R_est.

gravity = 9.80665;
g = ekf.skeleton.geometry;

% --- prediction: nominal strapdown ----------------------------------------
R = eulerToRotationMatrix3D(ekf.euler);
accBody = meas.imuAccel(:) - ekf.accelBias;
gyroBody = meas.imuGyro(:) - ekf.gyroBias;
accWorld = R * accBody - [0.0; 0.0; gravity];
ekf.velocity = ekf.velocity + accWorld * dt;
ekf.position = ekf.position + ekf.velocity * dt;

% ZYX euler rate mapping, adequate at walking attitudes.
roll = ekf.euler(1);
pitch = ekf.euler(2);
cr = cos(roll);
sr = sin(roll);
cp = max(cos(pitch), 1e-6);
tp = tan(pitch);
eulerRate = [1.0, sr * tp, cr * tp; 0.0, cr, -sr; 0.0, sr / cp, cr / cp] * gyroBody;
ekf.euler = ekf.euler + eulerRate * dt;

% Error-state covariance propagation, order:
%   [dpos(3) dvel(3) datt(3) dfoot1(3) .. dfoot4(3)]  (21 states)
F = eye(21);
F(1:3, 4:6) = eye(3) * dt;
F(4:6, 7:9) = -skew3(R * accBody) * dt;

contactProb = meas.contactProbability(:);
% Proper discrete-time process noise for continuous white-noise inputs.
% Acceleration noise drives velocity (and position through integration);
% gyro noise drives attitude; slip noise drives foot positions. The dt
% scaling follows the standard discretization of the continuous-time
% Lyapunov equation (Van Loan / Bloesch 2012 appendix).
sa2 = ekf.sigmaAccel^2;
sg2 = ekf.sigmaGyro^2;
Qd = zeros(21);
Qd(1:3, 1:3) = (sa2 * dt^3 / 3.0) * eye(3);
Qd(1:3, 4:6) = (sa2 * dt^2 / 2.0) * eye(3);
Qd(4:6, 1:3) = (sa2 * dt^2 / 2.0) * eye(3);
Qd(4:6, 4:6) = sa2 * dt * eye(3);
Qd(7:9, 7:9) = sg2 * dt * eye(3);
for leg = 1:4
    cp = min(max(contactProb(leg), 0.0), 1.0);
    sLeg = ekf.sigmaFootSlip * (1.0 - cp) + 1e-4 * cp;
    rows = 9 + 3 * leg - 2:9 + 3 * leg;
    Qd(rows, rows) = sLeg^2 * dt * eye(3);
end
ekf.covariance = F * ekf.covariance * F.' + Qd;
ekf.covariance = 0.5 * (ekf.covariance + ekf.covariance.');

% --- update: encoder foot kinematics --------------------------------------
legKin = jointToLeg3D(meas.jointPosition, zeros(size(meas.jointPosition)), g.thighLength);
innovationNorm = zeros(4, 1);
for leg = 1:4
    z = (legKin.position(leg, :) + [g.hipPositions(leg, 1:2), 0.0]).';
    fMinusP = ekf.footWorld(leg, :).' - ekf.position;
    predicted = R.' * fMinusP;
    residual = z - predicted;

    H = zeros(3, 21);
    H(:, 1:3) = -R.';
    H(:, 7:9) = R.' * skew3(fMinusP);
    H(:, 9 + 3 * leg - 2:9 + 3 * leg) = R.';

    % Measurement noise is uniform: the encoder kinematics are equally
    % valid in swing and stance. Contact probability modulates the foot
    % process noise only — swing feet diffuse freely so the correction
    % lands on the foot state, while anchored feet constrain the body.
    Rn = ekf.sigmaEncoderFoot^2 * eye(3);
    S = H * ekf.covariance * H.' + Rn;
    K = ekf.covariance * H.' / S;
    dx = K * residual;
    innovationNorm(leg) = residual.' / S * residual;

    ekf.position = ekf.position + dx(1:3);
    ekf.velocity = ekf.velocity + dx(4:6);
    dTheta = dx(7:9);
    R = (eye(3) + skew3(dTheta)) * R;
    ekf.euler = rotationMatrixToEuler3D(R);
    for leg2 = 1:4
        rows = 9 + 3 * leg2 - 2:9 + 3 * leg2;
        ekf.footWorld(leg2, :) = (ekf.footWorld(leg2, :).' + dx(rows)).';
    end
    ekf.covariance = (eye(21) - K * H) * ekf.covariance;
    ekf.covariance = 0.5 * (ekf.covariance + ekf.covariance.');
end

ekf.time = ekf.time + dt;
info = struct('innovationNorm', innovationNorm, ...
    'attitudeStdDeg', rad2deg(sqrt(max(diag(ekf.covariance(7:9, 7:9)), 0.0))));
end

function s = skew3(v)
s = [0.0, -v(3), v(2); v(3), 0.0, -v(1); -v(2), v(1), 0.0];
end
