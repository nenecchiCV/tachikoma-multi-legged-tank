function [passed, failedGates] = evaluate_stage6_jump_success(m)
%EVALUATE_STAGE6_JUMP_SUCCESS Apply the Stage-6 jump acceptance gates.
%   The gates intentionally combine task completion with physically usable
%   landing quality. Clearance uses a 2 mm numerical/contact tolerance rather
%   than exact zero; a finite side-wall force above 1 N is a riser strike even
%   when the minimum crossing clearance is positive.

failedGates = strings(0, 1);
if isfield(m, 'errorMessage') && string(m.errorMessage) ~= ""
    failedGates(end+1, 1) = "simulation error";
end
if m.faultOccurred
    failedGates(end+1, 1) = "FAULT transition";
end
if ~m.finishReached
    failedGates(end+1, 1) = "FINISH not reached";
end
if ~isfinite(m.minClearance) || m.minClearance <= -0.002
    failedGates(end+1, 1) = "insufficient clearance";
end
if ~isfinite(m.wallPeakX) || m.wallPeakX >= 1.0
    failedGates(end+1, 1) = "step-riser contact";
end
if ~isfinite(m.maxAbsRollPostLandingDeg) || m.maxAbsRollPostLandingDeg >= 10.0
    failedGates(end+1, 1) = "post-landing roll";
end
if isfield(m, 'maxAbsYawPostLandingDeviationDeg') && ...
        (~isfinite(m.maxAbsYawPostLandingDeviationDeg) || m.maxAbsYawPostLandingDeviationDeg >= 10.0)
    failedGates(end+1, 1) = "post-landing yaw deviation";
end
if ~isfinite(m.bodyHeightEnd) || m.bodyHeightEnd <= 0.55
    failedGates(end+1, 1) = "final body height";
end
if ~isfinite(m.rollEndDeg) || abs(m.rollEndDeg) >= 10.0
    failedGates(end+1, 1) = "final roll";
end
passed = isempty(failedGates);
end
