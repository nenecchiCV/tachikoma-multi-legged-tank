function result = run_3d_takeoff_case_with_overrides(caseData, overrides, tEnd)
%RUN_3D_TAKEOFF_CASE_WITH_OVERRIDES Worker-side parameterized bench wrapper.
%   The controller override store is process-local. This wrapper is therefore
%   used with parfeval so each parallel worker installs only its own sweep
%   case before running the independently initialized takeoff bench.

if nargin < 3 || isempty(tEnd)
    tEnd = 0.45;
end
if isempty(overrides)
    overrides = struct();
end
tachikomaControllerParamOverrides(overrides);
try
    [~, result] = run_3d_takeoff_bench(caseData, tEnd);
    tachikomaControllerParamOverrides([]);
catch err
    tachikomaControllerParamOverrides([]);
    rethrow(err);
end
end
