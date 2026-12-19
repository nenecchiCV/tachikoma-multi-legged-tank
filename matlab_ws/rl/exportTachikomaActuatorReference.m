function csvPath = exportTachikomaActuatorReference(outputPath)
%EXPORTTACHIKOMAACTUATORREFERENCE Export deterministic QDD actuator traces.
%   The Python Isaac Lab actuator implementation is regression-compared with
%   this file. Numeric variant IDs match slQddActuatorStepVector:
%   1=GIM8108-8, 2=GIM6010-8, 3=GM3506-2Hub, 4=RepeatMax24-27Hub.

if nargin < 1 || isempty(outputPath)
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    outputPath = fullfile(fileparts(rootDir), 'rl_ws', 'assets', 'actuator', 'qdd_reference.csv');
end
outputDir = fileparts(outputPath);
if ~isfolder(outputDir)
    mkdir(outputDir);
end

variants = {"GIM8108-8", "GIM6010-8", "GM3506-2Hub", "RepeatMax24-27Hub"};
dt = 0.0005;
frictionScale = 1.10;
nSteps = 160;
fid = fopen(outputPath, 'w', 'n', 'UTF-8');
if fid < 0
    error('exportTachikomaActuatorReference:openFailed', 'Could not open %s.', outputPath);
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, ['variantId,step,time,tauStatePrev,tauCmd,omega,dt,frictionScale,' ...
    'tauStateNext,tauOutput,tauLimit,power,saturated\n']);
for variantId = 1:numel(variants)
    p = qddActuatorParams(variants(variantId));
    tauState = 0.0;
    for step = 1:nSteps
        t = (step - 1) * dt;
        speedPhase = 2.0 * pi * (step - 1) / 80.0;
        omega = 0.75 * p.noLoadSpeed * sin(speedPhase) + ...
            0.20 * p.noLoadSpeed * sin(0.31 * speedPhase);
        tauCmd = 1.25 * p.peakTorque * sin(2.0 * pi * (step - 1) / 55.0) + ...
            0.20 * p.peakTorque * square(2.0 * pi * (step - 1) / 37.0);
        tauPrev = tauState;
        [tauState, info] = qddActuatorStep(tauPrev, tauCmd, omega, dt, p, frictionScale);
        fprintf(fid, '%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ...
            variantId, step, t, tauPrev, tauCmd, omega, dt, frictionScale, ...
            tauState, info.tauOutput, info.tauLimit, info.power, double(info.saturated));
    end
end
csvPath = outputPath;
fprintf('QDD actuator reference written: %s\n', csvPath);
end
