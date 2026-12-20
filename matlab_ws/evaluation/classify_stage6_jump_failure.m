function [cause, owner] = classify_stage6_jump_failure(m, passed)
%CLASSIFY_STAGE6_JUMP_FAILURE Evidence-based triage for jump-case failures.
%   The result is not a proof of root cause. It separates direct terrain/
%   landing gate failures from faults that already have estimator or leg-limit
%   evidence, so aggregate tables do not silently label every unsuccessful
%   case as "none".

if passed
    cause = "none";
    owner = "none";
    return;
end
if isfield(m, 'errorMessage') && string(m.errorMessage) ~= ""
    cause = "simulation error";
    owner = "test infrastructure";
    return;
end

cp = tachikomaController4LegParams('multibody');
incomplete = ~m.finishReached && m.modeEnd ~= cp.modeDrive;
if m.faultOccurred || incomplete
    cause = string(m.failureCausePrimary);
    owner = string(m.countermeasureOwner);
    if cause == "" || cause == "none"
        cause = "control/mechanism dynamic failure";
        owner = "control or mechanism";
    end
    return;
end

if isfinite(m.wallPeakX) && m.wallPeakX >= 1.0
    cause = "step-riser contact";
    owner = "control/trajectory precision";
    if isfield(m, 'jumpTriggerVxError') && isfinite(m.jumpTriggerVxError) && ...
            abs(m.jumpTriggerVxError) > 0.10
        owner = "estimation + control/trajectory precision";
    end
    return;
end
if ~isfinite(m.minClearance) || m.minClearance <= -0.002
    cause = "insufficient step clearance";
    owner = "control/mechanism/actuator margin";
    return;
end
if (isfinite(m.maxAbsRollPostLandingDeg) && m.maxAbsRollPostLandingDeg >= 10.0) || ...
        (isfield(m, 'maxAbsYawPostLandingDeviationDeg') && isfinite(m.maxAbsYawPostLandingDeviationDeg) && ...
        m.maxAbsYawPostLandingDeviationDeg >= 10.0) || ...
        (isfinite(m.rollEndDeg) && abs(m.rollEndDeg) >= 10.0) || ...
        (isfinite(m.bodyHeightEnd) && m.bodyHeightEnd <= 0.55)
    cause = "post-landing attitude instability";
    owner = "control or mechanism";
    return;
end
cause = "acceptance-gate failure";
owner = "control or mechanism";
end
