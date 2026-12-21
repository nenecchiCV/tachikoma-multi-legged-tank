function v = slPackStandingRlController(ctrl)
%SLPACKSTANDINGRLCONTROLLER Pack the standing RL controller state (48 wide).
%   Constants (gains, control rate, default posture) and the cached policy
%   weights are reconstructed by slUnpackStandingRlController.

v = zeros(48, 1);
v(1:12) = ctrl.lastAction;
v(13:24) = ctrl.prevCommandMatlab;
v(25:40) = ctrl.lastTorque16;
v(41:44) = ctrl.wheelAngleInt;
v(45) = ctrl.time;
v(46) = ctrl.nextUpdateTime;
v(47) = ctrl.numUpdates;
v(48) = double(ctrl.estopActive);
end
