function cmd = tachikomaWalkingCommandProfile(t, vec)
%TACHIKOMAWALKINGCOMMANDPROFILE Supervisory command of the walking scenarios.
%   Evaluates the time-dependent command (body velocity, pose reference,
%   mode request) for the scenario vector produced by
%   tachikomaWalkingScenarioVector. The profile is a deterministic function
%   of time so noise seeds only randomize sensor noise (C-02 reproducibility).
%
%   Timeline: the robot settles in STAND for t < tSettle with the wheel
%   speed servo, the wheel position lock engages at tSettle and the mode
%   request becomes WALK, and the motion command starts at tCommandStart.
%   GA1 profiles issue roll/pitch/height steps of +/- amplitude around the
%   reference with a dwell per step: 0 -> +amp -> -amp -> 0. GA2 profiles
%   ramp the velocity command up over commandRampTime, hold it for
%   commandDuration, then ramp back to zero.

profileType = round(vec(2));
tSettle = vec(3);
tCommandStart = vec(4);
vx = vec(5);
vy = vec(6);
wz = vec(7);
duration = vec(8);
ramp = max(vec(33), 1e-3);

cmd = struct();
cmd.bodyVelocityCommand = [0.0; 0.0; 0.0];
cmd.poseCommand = [0.0; 0.0; vec(14)];
cmd.modeRequest = 0.0;
cmd.wheelLockRequest = false;
cmd.walkingActive = false;

% Wheel lock / mode request timeline shared by every profile. The position
% lock engages at t = 0: walking scenarios start at rest in the nominal
% stance, and quasi-static force control requires the feet to be anchored
% in the rolling direction from the first tick — on free-rolling wheels any
% horizontal foot force accelerates the contact points away and no stable
% support polygon exists. The speed-servo pre-lock path remains for future
% DRIVE-to-WALK transitions where the wheels are still moving.
cmd.wheelLockRequest = true;
if t >= tSettle
    cmd.modeRequest = 2.0; % WALK
else
    cmd.modeRequest = 1.0; % STAND
end

if profileType >= 1 && profileType <= 3
    % GA1 pose steps: 0 -> +amp -> -amp -> 0 with one dwell per segment.
    dwell = max(vec(12), 0.5);
    rollRef = 0.0;
    pitchRef = 0.0;
    heightRef = vec(14);
    amp = 0.0;
    if profileType == 1
        amp = vec(9);
    elseif profileType == 2
        amp = vec(10);
    else
        amp = vec(11);
    end
    tau = t - tCommandStart;
    if tau >= 0.0
        segment = floor(tau / dwell);
        switch segment
            case 0
                level = 0.0;
            case 1
                level = 1.0;
            case 2
                level = -1.0;
            otherwise
                level = 0.0;
        end
        if profileType == 1
            rollRef = level * amp;
        elseif profileType == 2
            pitchRef = level * amp;
        else
            heightRef = vec(14) + level * amp;
        end
    end
    cmd.poseCommand = [rollRef; pitchRef; heightRef];
elseif profileType >= 4 && profileType <= 8
    % GA2 velocity profile: ramp up, hold, ramp down around zero.
    tau = t - tCommandStart;
    scale = 0.0;
    if tau >= 0.0 && tau < duration + 2.0 * ramp
        if tau < ramp
            scale = tau / ramp;
        elseif tau < ramp + duration
            scale = 1.0;
        else
            scale = 1.0 - (tau - ramp - duration) / ramp;
        end
    end
    scale = min(max(scale, 0.0), 1.0);
    cmd.bodyVelocityCommand = [vx * scale; vy * scale; wz * scale];
    cmd.walkingActive = scale > 0.0;
end
end
