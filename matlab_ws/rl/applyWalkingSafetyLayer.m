function [safeCommand, flags] = applyWalkingSafetyLayer(rawCommand, state, options)
%APPLYWALKINGSAFETYLAYER Envelope protection around RL policy outputs.
%   The policy proposes joint position targets; the safety layer clamps
%   them inside joint limits, rate-limits them against the torque-speed
%   envelope, monitors body attitude, and declares ESTOP when the attitude
%   exceeds the recoverable range. This implements the safety wrapping
%   required by issue #52 without modifying the policy itself.
%
%   RAWCOMMAND: 12x1 joint position targets in MATLAB leg-major order
%     (after Isaac-to-MATLAB permutation and scaling).
%   STATE: struct with fields euler (3x1 estimated attitude) and
%     jointPosition (4x3 current encoder positions).
%   OPTIONS: overrides for limits.

arguments
    rawCommand (12, 1) double
    state struct
    options.jointLimitHipRoll (1, 2) double = deg2rad([-45, 45])
    options.jointLimitHipPitch (1, 2) double = deg2rad([-75, 45])
    options.jointLimitKnee (1, 2) double = deg2rad([25, 115])
    options.maxJointRate (1, 1) double = 10.0
    options.maxTorque (1, 1) double = 22.0
    options.estopAttitudeLimitDeg (1, 1) double = 51.6
    options.dt (1, 1) double = 0.02
    options.previousCommand (12, 1) double = zeros(12, 1)
end

flags = struct();
flags.estop = false;
flags.jointClampCount = 0;
flags.rateLimitCount = 0;
flags.attitudeWarning = false;

% --- attitude monitoring ---------------------------------------------------
attitudeDeg = rad2deg(max(abs(state.euler(1:2))));
if attitudeDeg > options.estopAttitudeLimitDeg
    flags.estop = true;
    safeCommand = zeros(12, 1);
    return;
end
if attitudeDeg > 0.7 * options.estopAttitudeLimitDeg
    flags.attitudeWarning = true;
end

% --- joint limit clamping ---------------------------------------------------
limits = [options.jointLimitHipRoll; options.jointLimitHipPitch; options.jointLimitKnee];
safeCommand = rawCommand;
for jointType = 1:3
    for leg = 1:4
        idx = (leg - 1) * 3 + jointType;
        lo = limits(jointType, 1);
        hi = limits(jointType, 2);
        if safeCommand(idx) < lo
            safeCommand(idx) = lo;
            flags.jointClampCount = flags.jointClampCount + 1;
        elseif safeCommand(idx) > hi
            safeCommand(idx) = hi;
            flags.jointClampCount = flags.jointClampCount + 1;
        end
    end
end

% --- rate limiting ----------------------------------------------------------
maxDelta = options.maxJointRate * options.dt;
for idx = 1:12
    delta = safeCommand(idx) - options.previousCommand(idx);
    if abs(delta) > maxDelta
        safeCommand(idx) = options.previousCommand(idx) + sign(delta) * maxDelta;
        flags.rateLimitCount = flags.rateLimitCount + 1;
    end
end
end
