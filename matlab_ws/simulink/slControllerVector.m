function out = slControllerVector(in)
%SLCONTROLLERVECTOR Vector-input wrapper for the mode-switching controller.
%   The controller updates at 1 kHz while the surrounding plant integration
%   runs at 2 kHz. Between control ticks the previous actuator command held
%   in the external unit delay is reissued.

ctrlVec = in(1:11);
estVec = in(12:52);
uPrev = in(53:58);
t = in(59);
dt = 0.0005;
controlDecimation = 2;

p = tachikomaFrameParams();
cp = tachikomaControllerParams();
ctrl = slUnpackFrameController(ctrlVec);
est = slUnpackFrameEstimator(estVec);

doUpdate = mod(round(t / dt), controlDecimation) == 0;
if doUpdate
    [ctrlNext, u, info] = updateFrameController(ctrl, est, controlDecimation * dt, p, cp);
else
    ctrlNext = ctrl;
    u = uPrev;
    info = struct('mode', ctrl.mode, 'zRef', ctrl.zRef, 'vDes', ctrl.vDes);
end

out = zeros(20, 1);
out(1:11) = slPackFrameController(ctrlNext);
out(12:17) = u;
out(18) = info.mode;
out(19) = info.zRef;
out(20) = info.vDes;
end
