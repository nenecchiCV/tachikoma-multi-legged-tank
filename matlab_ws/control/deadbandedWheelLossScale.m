function scaleUse = deadbandedWheelLossScale(scale, cp)
%DEADBANDEDWHEELLOSSSCALE Smoothly activate friction adaptation outside nominal deadband.

scaleUse = 1.0;
if ~isfinite(scale)
    return;
end
delta = scale - 1.0;
deadband = 0.0;
if isfield(cp, 'wheelLossScaleDeadband')
    deadband = max(cp.wheelLossScaleDeadband, 0.0);
end
if abs(delta) > deadband
    outerBand = 2.0 * deadband;
    blend = min(max((abs(delta) - deadband) / max(outerBand - deadband, 1e-9), 0.0), 1.0);
    blend = blend * blend * (3.0 - 2.0 * blend);
    scaleUse = 1.0 + delta * blend;
end
scaleUse = min(max(scaleUse, 0.40), 2.50);
end
