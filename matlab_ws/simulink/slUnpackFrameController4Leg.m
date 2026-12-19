function ctrl = slUnpackFrameController4Leg(v)
%SLUNPACKFRAMECONTROLLER4LEG Unpack planar jump and supervisory state.

ctrl = struct();
ctrl.planar = slUnpackFrameController(v(1:11));
if numel(v) >= 12
    ctrl.planar.wheelLossScale = v(12);
else
    ctrl.planar.wheelLossScale = 1.0;
end
ctrl.mode = ctrl.planar.mode;
ctrl.tMode = ctrl.planar.tMode;
ctrl.faultReason = ctrl.planar.faultReason;
if numel(v) >= 18
    supervisor = struct();
    supervisor.mode = round(v(13));
    supervisor.targetMode = round(v(14));
    supervisor.previousMode = round(v(15));
    supervisor.tState = v(16);
    supervisor.jumpRequestLatch = logical(v(17));
    supervisor.recoveryComplete = logical(v(18));
else
    supervisor = initTachikomaModeManager(tachikomaModeConstants().driveCruise);
end
ctrl.supervisor = supervisor;
end
