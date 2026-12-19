function v = slPackFrameController4Leg(ctrl)
%SLPACKFRAMECONTROLLER4LEG Pack planar jump and supervisory controller state.
%   Elements 1--11 are the validated planar jump state. Element 12 is the
%   persistent wheel-loss estimate. Elements 13--18 are the Stage-1
%   high-level mode manager state.

v = zeros(18, 1);
v(1:11) = slPackFrameController(ctrl.planar);
if isfield(ctrl.planar, 'wheelLossScale')
    v(12) = ctrl.planar.wheelLossScale;
else
    v(12) = 1.0;
end
if isfield(ctrl, 'supervisor') && ~isempty(ctrl.supervisor)
    supervisor = ctrl.supervisor;
else
    supervisor = initTachikomaModeManager(tachikomaModeConstants().driveCruise);
end
v(13) = supervisor.mode;
v(14) = supervisor.targetMode;
v(15) = supervisor.previousMode;
v(16) = supervisor.tState;
v(17) = double(supervisor.jumpRequestLatch);
v(18) = double(supervisor.recoveryComplete);
end
