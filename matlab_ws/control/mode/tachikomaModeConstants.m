function modes = tachikomaModeConstants()
%TACHIKOMAMODECONSTANTS Numeric mode encoding shared by Stateflow and MIL.
%   WALK and DRIVE substates are deliberately encoded in disjoint decades so
%   a flat numeric bus can carry the complete supervisory state before a
%   dedicated Simulink enumeration is introduced for embedded deployment.

modes = struct();
modes.stand = 1;
modes.walkStanding = 10;
modes.walkWalking = 11;
modes.walkGaitBlend = 12;
modes.driveCruise = 20;
modes.driveJump = 21;
modes.transition = 30;
modes.estop = 90;
modes.recovery = 91;

modes.requestStand = 1;
modes.requestWalk = 2;
modes.requestDrive = 3;
modes.requestNone = 0;

modes.family = struct( ...
    'stand', 1, ...
    'walk', 10, ...
    'drive', 20, ...
    'transition', 30, ...
    'safety', 90);
end
