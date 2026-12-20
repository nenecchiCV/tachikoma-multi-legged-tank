function comparison = run_multibody_step_regression(seed, tEnd, outputDir)
%RUN_MULTIBODY_STEP_REGRESSION Compare planar MIL and multibody step-jump runs.
%   This is the Stage-2 G2 regression entry point. It uses the same seed and
%   controller in both harnesses, normalizes the multibody bus output into the
%   common result schema, and writes comparison artifacts when requested.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3, outputDir = ""; end
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir,'evaluation')); addpath(fullfile(rootDir,'simulink'));
milResult = run_tachikoma_frame_closed_loop(seed, tEnd, false, false);
mbResult = run_tachikoma_multibody_closed_loop(seed, tEnd);
mbCommon = normalize_multibody_step_result(mbResult, "planar-multibody");
comparison = compare_model_results({milResult, mbCommon}, ["planar-mil", "planar-multibody"], outputDir);
end
