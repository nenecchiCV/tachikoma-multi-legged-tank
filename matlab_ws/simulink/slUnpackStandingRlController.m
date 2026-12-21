function ctrl = slUnpackStandingRlController(v)
%SLUNPACKSTANDINGRLCONTROLLER Inverse of slPackStandingRlController.

ctrl = initStandingRlController();
ctrl.lastAction = v(1:12);
ctrl.prevCommandMatlab = v(13:24);
ctrl.lastTorque16 = v(25:40);
ctrl.wheelAngleInt = v(41:44);
ctrl.time = v(45);
ctrl.nextUpdateTime = v(46);
ctrl.numUpdates = v(47);
ctrl.estopActive = logical(v(48));
end
