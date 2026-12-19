function ctrl = initFrameController4Leg(cp)
%INITFRAMECONTROLLER4LEG Initialize the 4-leg controller state.
%   The longitudinal jump mode state is intentionally shared with the planar
%   controller; this object adds only the distribution-specific public state.

ctrl = struct();
ctrl.planar = initFrameController(cp);
ctrl.mode = ctrl.planar.mode;
ctrl.tMode = ctrl.planar.tMode;
ctrl.faultReason = ctrl.planar.faultReason;
ctrl.supervisor = initTachikomaModeManager(tachikomaModeConstants().driveCruise);
end
