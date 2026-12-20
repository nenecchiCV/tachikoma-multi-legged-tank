function out = slControllerVectorCore(in, variant)
%SLCONTROLLERVECTORCORE Vector-input wrapper for the mode-switching controller.
%   The controller updates at 1 kHz while the surrounding plant integration
%   runs at 2 kHz. Between control ticks the previous actuator command held
%   in the external unit delay is reissued. VARIANT selects the controller
%   parameter set ('frame' for the reduced-order plant, 'multibody' for the
%   planar multibody plant overrides).

ctrlVec = in(1:12);
estVec = in(13:53);
uPrev = in(54:59);
t = in(60);
dt = 0.0005;
controlDecimation = 2;

p = tachikomaFrameParams();
cp = tachikomaControllerParams(variant);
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

out = zeros(21, 1);
out(1:12) = slPackFrameController(ctrlNext);
out(13:18) = u;
out(19) = info.mode;
out(20) = info.zRef;
out(21) = info.vDes;
end
