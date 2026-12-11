function [T, summaries] = validate_multibody_seed_gate(seeds, tEnd, variant)
%VALIDATE_MULTIBODY_SEED_GATE Run the Stage-3 seed gate for planar multibody.
%   The gate is the G2 absolute criterion: FINISH, first-center-crossing
%   clearance of at least 0.051 m for both feet, and essentially zero flight
%   wall force. Production validation should call this with VARIANT
%   'multibody' and no experiment overrides installed.

if nargin < 1 || isempty(seeds)
    seeds = 1:5;
end
if nargin < 2 || isempty(tEnd)
    tEnd = 6.0;
end
if nargin < 3 || isempty(variant)
    variant = 'multibody';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end

summaries = struct();
rows = cell(numel(seeds), 1);
for k = 1:numel(seeds)
    s = run_multibody_param_case(seeds(k), tEnd, variant, struct());
    if k == 1
        summaries = repmat(s, numel(seeds), 1);
    else
        summaries(k) = s;
    end
    rows{k} = {s.seed, s.finishReached, s.modeEnd, ...
        s.crossingClearanceFront, s.crossingClearanceRear, ...
        s.wallPeakFlightX, s.absoluteSuccess, s.liftoffVx, s.liftoffVz, ...
        s.liftoffTheta, s.liftoffOmega, s.liftoffTimeDelta, ...
        s.landingTheta, s.landingOmega, s.pitchEnd, s.bodyXEnd};
end

T = cell2table(vertcat(rows{:}), 'VariableNames', { ...
    'seed','finish','modeEnd','clearanceFront','clearanceRear', ...
    'wallFlightX','absoluteSuccess','liftoffVx','liftoffVz', ...
    'liftoffTheta','liftoffOmega','liftoffDt','landingTheta', ...
    'landingOmega','pitchEnd','bodyXEnd'});
disp(T);
end
