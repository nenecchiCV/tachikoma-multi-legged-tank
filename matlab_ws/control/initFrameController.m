function ctrl = initFrameController(cp)
%INITFRAMECONTROLLER Initialize the mode state machine.

ctrl = struct();
ctrl.mode = cp.modeDrive;
ctrl.tMode = 0.0;
ctrl.zGround = 0.0;
ctrl.zRef = 0.0;
ctrl.vDes = 0.0;
ctrl.thetaRef = 0.0;
ctrl.wheelInt = 0.0;
ctrl.wheelLossScale = 1.0;
ctrl.relXLandFront = 0.0;
ctrl.relXLandRear = 0.0;
ctrl.relXLand = 0.0;
ctrl.landEntryZ = NaN;
ctrl.finishTime = NaN;
ctrl.faultReason = "";
end
