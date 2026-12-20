function [manager, status] = updateTachikomaModeManager(manager, command, estStatus, dt)
%UPDATETACHIKOMAMODEMANAGER Supervise STAND/WALK/DRIVE/TRANSITION/ESTOP/RECOVERY.
%   The manager owns only mode admission and safety inhibition. Continuous
%   motion generation remains in the mode-specific controllers. ESTOP is
%   accepted from every state and disables torque immediately. Mode family
%   changes pass through TRANSITION so posture reconfiguration can be made
%   explicit and time-bounded.

modes = tachikomaModeConstants();
if nargin < 2 || isempty(command), command = struct(); end
if nargin < 3 || isempty(estStatus), estStatus = struct(); end
if nargin < 4 || isempty(dt), dt = 0.001; end

request = fieldValue(command, 'modeRequest', modes.requestNone);
request = normalizeRequest(request, modes);
estopRequest = logical(fieldValue(command, 'estop', false));
recoveryRequest = logical(fieldValue(command, 'recoveryRequest', false));
jumpRequest = logical(fieldValue(command, 'jumpRequest', false));
if isstruct(command) && isfield(command, 'bodyVelocityCommand') && ~isempty(command.bodyVelocityCommand)
    bodySpeed = sum(abs(command.bodyVelocityCommand(1:3)));
else
    bodySpeed = abs(fieldValue(command, 'bodyVelocityX', 0.0)) + ...
        abs(fieldValue(command, 'bodyVelocityY', 0.0)) + ...
        abs(fieldValue(command, 'yawRate', 0.0));
end
gaitBlendActive = logical(fieldValue(estStatus, 'gaitBlendActive', false));
jumpActive = logical(fieldValue(estStatus, 'jumpActive', manager.mode == modes.driveJump));
jumpComplete = logical(fieldValue(estStatus, 'jumpComplete', false));
jumpFault = logical(fieldValue(estStatus, 'jumpFault', false));
postureStable = logical(fieldValue(estStatus, 'postureStable', true));
recoveryComplete = logical(fieldValue(estStatus, 'recoveryComplete', manager.recoveryComplete));
transitionTime = fieldValue(estStatus, 'transitionTime', 0.20);

manager.tState = manager.tState + dt;
if jumpRequest
    manager.jumpRequestLatch = true;
end

if estopRequest && manager.mode ~= modes.estop
    manager = enterMode(manager, modes.estop);
else
    switch manager.mode
        case modes.estop
            if ~estopRequest && recoveryRequest
                manager = enterMode(manager, modes.recovery);
            end

        case modes.recovery
            if recoveryComplete || postureStable && manager.tState > transitionTime
                manager.recoveryComplete = true;
                manager = enterMode(manager, modes.stand);
            end

        case modes.stand
            if request == modes.requestWalk
                manager = enterMode(manager, modes.walkStanding);
            elseif request == modes.requestDrive
                manager = enterTransition(manager, modes.driveCruise);
            end

        case modes.walkStanding
            if request == modes.requestDrive
                manager = enterTransition(manager, modes.driveCruise);
            elseif request == modes.requestStand
                manager = enterMode(manager, modes.stand);
            elseif bodySpeed > 1e-4
                manager = enterMode(manager, modes.walkWalking);
            end

        case modes.walkWalking
            if request == modes.requestDrive
                manager = enterTransition(manager, modes.driveCruise);
            elseif request == modes.requestStand
                manager = enterTransition(manager, modes.stand);
            elseif gaitBlendActive
                manager = enterMode(manager, modes.walkGaitBlend);
            elseif bodySpeed <= 1e-4
                manager = enterMode(manager, modes.walkStanding);
            end

        case modes.walkGaitBlend
            if request == modes.requestDrive
                manager = enterTransition(manager, modes.driveCruise);
            elseif request == modes.requestStand
                manager = enterTransition(manager, modes.stand);
            elseif ~gaitBlendActive
                manager = enterMode(manager, modes.walkWalking);
            end

        case modes.driveCruise
            if request == modes.requestWalk
                manager = enterTransition(manager, modes.walkStanding);
            elseif request == modes.requestStand
                manager = enterTransition(manager, modes.stand);
            elseif manager.jumpRequestLatch
                manager.jumpRequestLatch = false;
                manager = enterMode(manager, modes.driveJump);
            end

        case modes.driveJump
            if jumpComplete
                manager = enterMode(manager, modes.driveCruise);
            elseif jumpFault
                manager = enterMode(manager, modes.recovery);
            elseif ~jumpActive
                manager = enterMode(manager, modes.driveCruise);
            end

        case modes.transition
            if manager.tState >= transitionTime && postureStable
                manager = enterMode(manager, manager.targetMode);
            end

        otherwise
            manager = enterMode(manager, modes.estop);
    end
end

status = struct();
status.mode = manager.mode;
status.targetMode = manager.targetMode;
status.previousMode = manager.previousMode;
status.family = modeFamily(manager.mode, modes);
status.inTransition = manager.mode == modes.transition;
status.estopActive = manager.mode == modes.estop;
status.recoveryActive = manager.mode == modes.recovery;
status.walkActive = any(manager.mode == [modes.walkStanding, modes.walkWalking, modes.walkGaitBlend]);
status.driveActive = any(manager.mode == [modes.driveCruise, modes.driveJump]);
status.jumpActive = manager.mode == modes.driveJump;
status.torqueEnable = manager.mode ~= modes.estop;
status.legControlEnable = status.torqueEnable;
status.wheelDriveEnable = status.torqueEnable && any(manager.mode == [modes.driveCruise, modes.driveJump, modes.transition]);
status.jumpEnable = manager.mode == modes.driveJump;
status.zeroEffort = manager.mode == modes.estop;
end

function manager = enterTransition(manager, targetMode)
modes = tachikomaModeConstants();
if manager.mode == modes.transition && manager.targetMode == targetMode
    return;
end
manager.previousMode = manager.mode;
manager.mode = modes.transition;
manager.targetMode = targetMode;
manager.tState = 0.0;
end

function manager = enterMode(manager, mode)
manager.previousMode = manager.mode;
manager.mode = mode;
manager.targetMode = mode;
manager.tState = 0.0;
end

function value = fieldValue(s, name, defaultValue)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
    value = s.(name);
else
    value = defaultValue;
end
end

function request = normalizeRequest(request, modes)
if isstring(request) || ischar(request)
    key = lower(string(request));
    if key == "stand"
        request = modes.requestStand;
    elseif key == "walk"
        request = modes.requestWalk;
    elseif key == "drive"
        request = modes.requestDrive;
    else
        request = modes.requestNone;
    end
end
if ~any(request == [modes.requestNone, modes.requestStand, modes.requestWalk, modes.requestDrive])
    request = modes.requestNone;
end
end

function family = modeFamily(mode, modes)
if any(mode == [modes.walkStanding, modes.walkWalking, modes.walkGaitBlend])
    family = modes.family.walk;
elseif any(mode == [modes.driveCruise, modes.driveJump])
    family = modes.family.drive;
elseif mode == modes.transition
    family = modes.family.transition;
elseif any(mode == [modes.estop, modes.recovery])
    family = modes.family.safety;
else
    family = modes.family.stand;
end
end
