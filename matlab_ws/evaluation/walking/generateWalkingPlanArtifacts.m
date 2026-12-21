function artifacts = generateWalkingPlanArtifacts(outputDir, options)
%GENERATEWALKINGPLANARTIFACTS Produce walking-planner visualization artifacts.
%   Runs the kinematic replay bench on flat ground, the GA3 heightfield, and
%   the GA3 block terrain, saving one plan-view figure per case plus a
%   metrics summary mat file. These artifacts are the acceptance evidence for
%   the walking-gait planner (issue #50): planned footholds, committed
%   contacts, support polygons at swing events, the body reference path, and
%   the per-case quasi-static margin summary.

arguments
    outputDir string = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
        'results', 'walking_plan')
    options.duration (1, 1) double = 10.0
    options.velocityCommand (3, 1) double = [0.08; 0.0; 0.0]
end

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

cases = struct();
cases.flat = struct('label', 'flat', 'terrain', [], 'useMap', false);
cases.heightfield = struct('label', 'heightfield', 'terrain', ...
    generateTachikomaTerrain(struct('noiseAmplitude', 0.038, 'noiseSeed', 3)), 'useMap', true);
cases.blocks = struct('label', 'blocks', 'terrain', ...
    generateTachikomaTerrain(struct('blockHeight', 0.069, 'blockDensity', 0.35, ...
    'blockSeed', 5, 'noiseAmplitude', 0.01)), 'useMap', true);
% Heightmap-blind case: truth terrain present, perception product withheld.
cases.heightfieldBlind = struct('label', 'heightfield_blind', 'terrain', ...
    cases.heightfield.terrain, 'useMap', false);

names = fieldnames(cases);
artifacts = struct();
artifacts.cases = struct();
for k = 1:numel(names)
    spec = cases.(names{k});
    if isempty(spec.terrain)
        [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=options.velocityCommand, ...
            duration=options.duration);
        [fig, ax] = plotTachikomaWalkingPlan(planLog);
    else
        [planLog, ~] = simulateWalkingPlanReplay(velocityCommand=options.velocityCommand, ...
            duration=options.duration, terrain=spec.terrain, useHeightMap=spec.useMap);
        [fig, ax] = plotTachikomaWalkingPlan(planLog, terrain=spec.terrain);
    end
    titleText = sprintf('walking plan replay — %s (min swing margin %+.1f mm, %d steps)', ...
        spec.label, 1e3 * planLog.metrics.minSwingMargin, planLog.metrics.stepCount);
    title(ax, titleText);
    pngPath = fullfile(outputDir, sprintf('walking_plan_%s.png', spec.label));
    exportgraphics(fig, pngPath, 'Resolution', 150);
    artifacts.cases.(names{k}) = struct('label', spec.label, 'png', pngPath, ...
        'metrics', planLog.metrics);
    close(fig);
end

artifacts.outputDir = char(outputDir);
save(fullfile(outputDir, 'walking_plan_metrics.mat'), '-struct', 'artifacts');
fprintf('walking plan artifacts written to %s\n', outputDir);
for k = 1:numel(names)
    m = artifacts.cases.(names{k}).metrics;
    fprintf('  %-18s minSwingMargin %+6.2f mm   steps %d   avgSpeed %.3f m/s\n', ...
        names{k}, 1e3 * m.minSwingMargin, m.stepCount, m.averageForwardSpeed);
end
end
