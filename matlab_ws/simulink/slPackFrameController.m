function v = slPackFrameController(ctrl)
%SLPACKFRAMECONTROLLER Pack controller discrete state into a numeric vector.

v = zeros(11, 1);
v(1) = ctrl.mode;
v(2) = ctrl.tMode;
v(3) = ctrl.zGround;
v(4) = ctrl.zRef;
v(5) = ctrl.vDes;
v(6) = ctrl.thetaRef;
v(7) = ctrl.wheelInt;
v(8) = ctrl.relXLandFront;
v(9) = ctrl.relXLandRear;
v(10) = ctrl.relXLand;
v(11) = ctrl.finishTime;
if ~isfinite(v(11))
    v(11) = -1.0; % finite sentinel for unset finish time
end
end
