function run_multibody_case_file(seed, tEnd, variant, overrideFile, outputFile, saveFull)
%RUN_MULTIBODY_CASE_FILE Run one parameter case in a batch MATLAB process.
%   OVERRIDEFILE is a MAT-file containing a struct named `overrides`. The
%   compact summary produced by RUN_MULTIBODY_PARAM_CASE is saved to OUTPUTFILE.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3 || isempty(variant), variant = 'multibody'; end
if nargin < 4 || isempty(overrideFile), overrideFile = ''; end
if nargin < 5 || isempty(outputFile), outputFile = 'multibody_case_result.mat'; end
if nargin < 6 || isempty(saveFull), saveFull = false; end

rootDir = fileparts(fileparts(mfilename('fullpath')));
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end

if ~isempty(overrideFile)
    data = load(overrideFile, 'overrides');
    overrides = data.overrides;
else
    overrides = struct();
end

if saveFull
    [summary, result, pm] = run_multibody_param_case(seed, tEnd, variant, overrides);
    save(outputFile, 'summary', 'result', 'pm', 'seed', 'tEnd', 'variant', 'overrides', '-v7.3');
else
    summary = run_multibody_param_case(seed, tEnd, variant, overrides);
    save(outputFile, 'summary', 'seed', 'tEnd', 'variant', 'overrides');
end
end
