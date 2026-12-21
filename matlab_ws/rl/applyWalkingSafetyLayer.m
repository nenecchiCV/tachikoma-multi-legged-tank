function [safeCommand, flags] = applyWalkingSafetyLayer(rawCommand, state, options)
%APPLYWALKINGSAFETYLAYER Envelope protection around RL policy outputs.
%   The policy proposes joint position targets; the safety layer clamps
%   them inside joint limits, rate-limits them against the torque-speed
%   envelope, monitors body attitude, and declares ESTOP when the attitude
%   exceeds the recoverable range. This implements the safety wrapping
%   required by issue #52 without modifying the policy itself.
%
%   RAWCOMMAND: 12x1 joint position targets in MATLAB leg-major order
%     (after Isaac-to-MATLAB permutation and scaling). The knee dimensions
%     are logical knee-absolute angles (jointToLeg3D convention).
%   STATE: struct with fields euler (3x1 estimated attitude) and
%     jointPosition (4x3 current encoder positions).
%   OPTIONS: overrides for limits.
%
%   Knee limit geometry: the physical limit acts on the thigh-relative
%   flexion angle qRel = qAbs - qHipPitch with a magnitude of 25-115 deg
%   (URDF/Simscape joint limits). Front knees flex negative (nominal qRel
%   -78 deg) and rear knees positive, so the allowed absolute-knee range
%   depends on the commanded hip pitch and carries the leg sign:
%     qAbs = qHipPitch + qRel,  qRel in sign(leg) * [25, 115] deg.

arguments
    rawCommand (12, 1) double
    state struct
    options.jointLimitHipRoll (1, 2) double = deg2rad([-45, 45])
    options.jointLimitHipPitch (1, 2) double = deg2rad([-75, 45])
    options.kneeFlexionLimitDeg (1, 2) double = [25, 115]
    options.frontLegs (1, 2) double = [1, 2]
    options.maxJointRate (1, 1) double = 10.0
    options.maxTorque (1, 1) double = 22.0
    options.estopAttitudeLimitDeg (1, 1) double = 51.6
    options.dt (1, 1) double = 0.02
    options.previousCommand (12, 1) double = reshape(nominalJointPositions3D().', 12, 1)
end

flags = struct();
flags.estop = false;
flags.zeroEffort = false;
flags.jointClampCount = 0;
flags.rateLimitCount = 0;
flags.attitudeWarning = false;

% --- attitude monitoring ---------------------------------------------------
attitudeDeg = rad2deg(max(abs(state.euler(1:2))));
if attitudeDeg > options.estopAttitudeLimitDeg
    % The command is a joint POSITION target, so a zero vector would drive
    % every joint toward 0 rad (knee outside its flexion range, legs fully
    % extended). ESTOP instead holds the measured posture, clamped into the
    % joint limits, and raises zeroEffort so the execution layer drops the
    % MIT-mode stiffness/feedforward (same contract as the supervisor's
    % zeroEffort in updateFrameController4Leg).
    flags.estop = true;
    flags.zeroEffort = true;
    [safeCommand, ~] = clampCommandToJointLimits(reshape(state.jointPosition.', 12, 1), options);
    return;
end
if attitudeDeg > 0.7 * options.estopAttitudeLimitDeg
    flags.attitudeWarning = true;
end

% --- joint limit clamping ---------------------------------------------------
[safeCommand, flags.jointClampCount] = clampCommandToJointLimits(rawCommand, options);

% --- rate limiting ----------------------------------------------------------
% The previous command is clamped into the joint limits first. A rate-limited
% step from an in-limit value toward an in-limit target stays inside the
% limits in the hip dimensions; the knee dimensions are re-clamped after
% rate limiting because their absolute-angle bounds move with the pitch
% command.
[previousCommand, ~] = clampCommandToJointLimits(options.previousCommand(:), options);
maxDelta = options.maxJointRate * options.dt;
rateLimited = safeCommand;
for idx = 1:12
    delta = safeCommand(idx) - previousCommand(idx);
    if abs(delta) > maxDelta
        rateLimited(idx) = previousCommand(idx) + sign(delta) * maxDelta;
        flags.rateLimitCount = flags.rateLimitCount + 1;
    end
end
[safeCommand, kneeReclamp] = clampCommandToJointLimits(rateLimited, options);
flags.jointClampCount = flags.jointClampCount + kneeReclamp;
end

function [command, clampCount] = clampCommandToJointLimits(command, options)
%CLAMPCOMMANDTOJOINTLIMITS Clamp a leg-major command into the joint limits.
%   Hip pitch is clamped first; the knee-absolute clamp then uses the
%   clamped pitch so the pair stays consistent with the physical
%   thigh-relative flexion limits.
clampCount = 0;
for leg = 1:4
    idxRoll = (leg - 1) * 3 + 1;
    idxPitch = (leg - 1) * 3 + 2;
    idxKnee = (leg - 1) * 3 + 3;

    [command(idxRoll), clamped] = clampValue(command(idxRoll), options.jointLimitHipRoll);
    clampCount = clampCount + clamped;
    [command(idxPitch), clamped] = clampValue(command(idxPitch), options.jointLimitHipPitch);
    clampCount = clampCount + clamped;

    if any(leg == options.frontLegs)
        flexionSign = -1.0;
    else
        flexionSign = 1.0;
    end
    flexion = deg2rad(options.kneeFlexionLimitDeg);
    qRelLimits = sort(flexionSign * flexion);
    qRel = command(idxKnee) - command(idxPitch);
    [qRel, clamped] = clampValue(qRel, qRelLimits);
    clampCount = clampCount + clamped;
    command(idxKnee) = command(idxPitch) + qRel;
end
end

function [value, clamped] = clampValue(value, limits)
clamped = 0;
if value < limits(1)
    value = limits(1);
    clamped = 1;
elseif value > limits(2)
    value = limits(2);
    clamped = 1;
end
end
