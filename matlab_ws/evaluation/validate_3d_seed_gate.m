function [T, summaries, results] = validate_3d_seed_gate(seeds, tEnd, options)
%VALIDATE_3D_SEED_GATE Run the Stage-5 seed gate for the 4-leg 3-D multibody.
%   The gate records FINISH arrival, edge clearance, side-wall contact force,
%   roll/pitch/yaw excursions, and joint torque/power peaks for seeds 1-5.
%   Simulations are independent and run in parallel on the active parallel
%   pool when one exists. Options:
%     parallel      - use parfeval on the current pool (default true)
%     overrides     - experiment-only controller parameter override struct
%     rollTol       - post-landing roll tolerance in rad (default 5 deg)
%     yawTol        - post-landing yaw-deviation tolerance in rad (default 5 deg)
%     returnResults - return per-seed phase-metric evidence for envelope
%                     analysis without transferring large raw Simulink logs
%                     (default false)

arguments
    seeds (1, :) double = 1:5
    tEnd (1, 1) double = 6.0
    options.parallel (1, 1) logical = true
    options.overrides (1, 1) struct = struct()
    options.rollTol (1, 1) double = deg2rad(5)
    options.yawTol (1, 1) double = deg2rad(5)
    options.returnResults (1, 1) logical = false
end

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/mode','evaluation','simulink','simulink/multibody'}
    addpath(fullfile(rootDir, rel{1}));
end

nSeed = numel(seeds);
useParallel = options.parallel && ~isempty(gcp('nocreate'));
collected = cell(nSeed, 1);
results = cell(nSeed, 1);
nOut = 1 + double(options.returnResults);
if useParallel
    futures = parallel.FevalFuture.empty(0, nSeed);
    poolobj = gcp;
    for k = 1:nSeed
        futures(k) = parfeval(poolobj, @run_3d_mb_param_case, nOut, seeds(k), tEnd, options.overrides);
    end
    for k = 1:nSeed
        if options.returnResults
            [collected{k}, results{k}] = fetchOutputs(futures(k));
        else
            collected{k} = fetchOutputs(futures(k));
        end
    end
else
    for k = 1:nSeed
        if options.returnResults
            [collected{k}, results{k}] = run_3d_mb_param_case(seeds(k), tEnd, options.overrides);
        else
            collected{k} = run_3d_mb_param_case(seeds(k), tEnd, options.overrides);
        end
    end
end
summaries = vertcat(collected{:});
if options.returnResults
    results = vertcat(results{:});
else
    results = [];
end

rows = cell(nSeed, 1);
for k = 1:nSeed
    s = summaries(k);
    attitudeOk = s.maxAbsRollPostLanding < options.rollTol && ...
        s.maxAbsYawPostLanding < options.yawTol;
    rows{k} = {s.seed, s.finishReached, s.modeEnd, s.minClearanceFront, ...
        s.minClearanceRear, s.minClearance, s.wallPeakX, s.wallPeakFlightX, ...
        rad2deg(s.maxAbsRoll), rad2deg(s.maxAbsPitch), rad2deg(s.maxAbsYaw), ...
        rad2deg(s.maxAbsRollPostLanding), rad2deg(s.maxAbsYawPostLanding), ...
        s.peakPowerTotal, attitudeOk};
end

T = cell2table(vertcat(rows{:}), 'VariableNames', { ...
    'seed','finish','modeEnd','clearanceFront','clearanceRear','clearanceMin', ...
    'wallX','wallFlightX','rollMaxDeg','pitchMaxDeg','yawMaxDeg', ...
    'rollPostDeg','yawPostDeg','peakPowerW','attitudeOk'});
disp(T);
end
