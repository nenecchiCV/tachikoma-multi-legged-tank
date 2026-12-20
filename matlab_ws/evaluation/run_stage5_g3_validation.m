function artifacts = run_stage5_g3_validation(seeds, tEnd, options)
%RUN_STAGE5_G3_VALIDATION Run and archive the Stage-5 gate evidence.
%   Executes the production 4-leg 3-D seed gate, writes the gate table and
%   actuator-envelope plot, runs the signal-separation audit, and saves
%   memory-efficient phase-metric evidence under matlab_ws/results for local
%   inspection. Raw Simulink logs are intentionally not transferred or saved;
%   the compact CSV/PNG evidence is written to docs/plan/assets for the G3 report.

arguments
    seeds (1, :) double = 1:5
    tEnd (1, 1) double = 6.0
    options.parallel (1, 1) logical = true
    options.assetDir (1, 1) string = ""
    options.resultsDir (1, 1) string = ""
    options.rollTol (1, 1) double = deg2rad(5)
    options.yawTol (1, 1) double = deg2rad(5)
end

matlabWsDir = resolve_tachikoma_matlab_ws();
repoDir = fileparts(matlabWsDir);
if strlength(options.assetDir) == 0
    options.assetDir = string(fullfile(repoDir, 'docs', 'plan', 'assets'));
end
if strlength(options.resultsDir) == 0
    options.resultsDir = string(fullfile(matlabWsDir, 'results', 'stage5_g3'));
end
if ~isfolder(options.assetDir)
    mkdir(options.assetDir);
end
if ~isfolder(options.resultsDir)
    mkdir(options.resultsDir);
end

[T, summaries, results] = validate_3d_seed_gate(seeds, tEnd, ...
    parallel=options.parallel, overrides=struct(), ...
    rollTol=options.rollTol, yawTol=options.yawTol, returnResults=true);

artifacts = struct();
artifacts.gateTable = T;
artifacts.summaries = summaries;
artifacts.gateCsv = fullfile(options.assetDir, 'stage5_g3_seed_gate.csv');
artifacts.envelopePng = fullfile(options.assetDir, 'stage5_g3_actuator_envelope.png');
artifacts.resultsMat = fullfile(options.resultsDir, 'stage5_g3_results.mat');
artifacts.auditTxt = fullfile(options.assetDir, 'stage5_g3_signal_audit.txt');

writetable(T, artifacts.gateCsv);
artifacts.envelope = plot_3d_actuator_envelope(results, artifacts.envelopePng);
artifacts.signalAudit = audit_3d_signal_separation();
write_signal_audit_text(artifacts.signalAudit, artifacts.auditTxt);
save(artifacts.resultsMat, 'T', 'summaries', 'results', '-v7.3');

artifacts.allFinish = all(T.finish);
artifacts.clearanceMin = min(T.clearanceMin);
artifacts.wallMax = max(T.wallX);
artifacts.attitudeAllOk = all(T.attitudeOk);
artifacts.passed = artifacts.allFinish && artifacts.attitudeAllOk && ...
    artifacts.wallMax <= 1.0 && artifacts.signalAudit.passed;

fprintf('Stage-5 G3 validation: finish=%d/%d, clearanceMin=%.3f m, wallMax=%.1f N, attitude=%d/%d, audit=%d, pass=%d\n', ...
    nnz(T.finish), height(T), artifacts.clearanceMin, artifacts.wallMax, ...
    nnz(T.attitudeOk), height(T), artifacts.signalAudit.passed, artifacts.passed);
end

function write_signal_audit_text(report, outputFile)
fid = fopen(outputFile, 'w');
if fid < 0
    error('run_stage5_g3_validation:auditFileOpen', 'Cannot open %s.', outputFile);
end
cleanupObj = onCleanup(@() fclose(fid));
fprintf(fid, 'Stage-5 3D signal separation audit\n');
fprintf(fid, 'model: %s\n', report.model);
fprintf(fid, 'passed: %d\n', report.passed);
fprintf(fid, 'violations: %d\n', numel(report.violations));
for k = 1:numel(report.violations)
    fprintf(fid, '- %s\n', report.violations(k));
end
end
