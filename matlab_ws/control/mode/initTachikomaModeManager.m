function manager = initTachikomaModeManager(initialMode)
%INITTACHIKOMAMODEMANAGER Initialize supervisory mode-manager state.

modes = tachikomaModeConstants();
if nargin < 1 || isempty(initialMode)
    initialMode = modes.stand;
end
manager = struct();
manager.mode = initialMode;
manager.targetMode = initialMode;
manager.previousMode = initialMode;
manager.tState = 0.0;
manager.jumpRequestLatch = false;
manager.recoveryComplete = false;
end
