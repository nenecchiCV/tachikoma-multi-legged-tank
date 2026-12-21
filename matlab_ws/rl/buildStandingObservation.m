function obs = buildStandingObservation(estOut, jointPosition, jointVelocity, lastAction, defaultJointPosition)
%BUILDSTANDINGOBSERVATION Construct the 45-dim policy observation vector.
%   All inputs must originate from the estimator side of the signal
%   separation boundary: estimated body state, encoder readings, and the
%   previous policy action. Never pass plant truth. The ordering matches
%   the Isaac Lab standing task exactly:
%     [baseLinVelBody(3); baseAngVelBody(3); projectedGravity(3);
%      jointPosRel(12); jointVelRel(12); lastAction(12)]
%
%   Joint dimensions use the Isaac Lab joint-type-major ordering (all
%   hip_roll, then all hip_pitch, then all knee). Isaac observes the raw
%   articulation coordinates, so the knee dimensions use the thigh-relative
%   angle qRel = qAbs - qHipPitch and the thigh-relative rate, both as
%   deviations from the default posture. Inputs here use the logical MIT
%   knee-absolute convention of jointToLeg3D; the conversion to the
%   articulation-relative observation coordinates happens in this function.
%
%   ESTOUT: walking estimator output (position, velocity, euler).
%   JOINTPOSITION/JOINTVELOCITY: 4x3 encoder data in jointToLeg3D convention
%     (knee column is the absolute angle).
%   LASTACTION: 12x1 previous policy action (Isaac joint ordering).
%   DEFAULTJOINTPOSITION: 4x3 default joint configuration (knee absolute).

arguments
    estOut struct
    jointPosition (4, 3) double
    jointVelocity (4, 3) double
    lastAction (12, 1) double
    defaultJointPosition (4, 3) double
end

R = eulerToRotationMatrix3D(estOut.euler);
baseLinVelBody = R.' * estOut.velocity(:);

if isfield(estOut, 'gyroBody')
    baseAngVelBody = estOut.gyroBody(:);
else
    baseAngVelBody = zeros(3, 1);
end

projectedGravity = R.' * [0.0; 0.0; -1.0];

% Convert the logical knee-absolute coordinates to the articulation
% thigh-relative coordinates observed by the Isaac policy.
posArticulation = jointPosition;
posArticulation(:, 3) = jointPosition(:, 3) - jointPosition(:, 2);
velArticulation = jointVelocity;
velArticulation(:, 3) = jointVelocity(:, 3) - jointVelocity(:, 2);
defArticulation = defaultJointPosition;
defArticulation(:, 3) = defaultJointPosition(:, 3) - defaultJointPosition(:, 2);

% Convert MATLAB leg-major 4x3 to Isaac joint-type-major 12x1.
P = jointOrderingIsaacLab('matlabToIsaac');
posFlatMatlab = reshape(posArticulation.', [], 1);
velFlatMatlab = reshape(velArticulation.', [], 1);
defFlatMatlab = reshape(defArticulation.', [], 1);
jointPosRel = P * (posFlatMatlab - defFlatMatlab);
jointVelIsaac = P * velFlatMatlab;

obs = [baseLinVelBody; baseAngVelBody; projectedGravity; ...
    jointPosRel; jointVelIsaac; lastAction];
end
