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
ctrl.finishTime = v(11);
if ctrl.finishTime < 0
    ctrl.finishTime = NaN;
end
ctrl.faultReason = "";
end
