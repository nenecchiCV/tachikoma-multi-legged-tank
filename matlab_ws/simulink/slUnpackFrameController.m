function ctrl = slUnpackFrameController(v)
%SLUNPACKFRAMECONTROLLER Unpack controller discrete state from a vector.

ctrl = struct();
ctrl.mode = round(v(1));
ctrl.tMode = v(2);
ctrl.zGround = v(3);
ctrl.zRef = v(4);
ctrl.vDes = v(5);
ctrl.thetaRef = v(6);
ctrl.wheelInt = v(7);
ctrl.relXLandFront = v(8);
ctrl.relXLandRear = v(9);
ctrl.relXLand = v(10);
ctrl.landEntryZ = v(11);
if ctrl.landEntryZ < 0
    ctrl.landEntryZ = NaN;
end
if numel(v) >= 12 && isfinite(v(12))
    ctrl.wheelLossScale = v(12);
else
    ctrl.wheelLossScale = 1.0;
end
ctrl.finishTime = NaN;
ctrl.faultReason = "";
end
