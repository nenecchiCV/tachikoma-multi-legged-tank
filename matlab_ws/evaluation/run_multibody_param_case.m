function [summary, result, pm] = run_multibody_param_case(seed, tEnd, variant, overrides)
%RUN_MULTIBODY_PARAM_CASE Run one multibody simulation and return compact metrics.
%   This helper keeps parameter sweeps independent of the large Simscape logs.
%   OVERRIDES is a struct of experiment-only controller parameter overrides.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3 || isempty(variant), variant = 'multibody'; end
if nargin < 4 || isempty(overrides), overrides = struct(); end

rootDir = fileparts(fileparts(mfilename('fullpath')));
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','evaluation','simulink'}
    addpath(fullfile(rootDir, rel{1}));
end

% The variant and overrides live in persistent stores read by the Simulink
% wrapper. Restore the production defaults afterwards so a sweep cannot leak
% into later production runs (including the frame variant) in this session.
cleanup = onCleanup(@() restoreProductionSelection());
tachikomaMultibodyControllerVariant(variant);
tachikomaControllerParamOverrides(overrides);
result = run_tachikoma_multibody_closed_loop(seed, tEnd);
pm = result.phaseMetrics;
summary = struct();
summary.seed = seed;
summary.tEnd = tEnd;
summary.variant = string(variant);
summary.overrides = overrides;
summary.modeEnd = pm.modeEnd;
summary.bodyXEnd = result.summary.bodyXEnd;
summary.bodyHeightEnd = result.summary.bodyHeightEnd;
summary.pitchEnd = result.summary.pitchEnd;
summary.driveTime = pm.drive.time;
summary.crouchTime = pm.crouch.time;
summary.boostExitTime = pm.boostExit.time;
summary.boostExitX = pm.boostExit.x;
summary.boostExitVx = pm.boostExit.vx;
summary.boostExitVz = pm.boostExit.vz;
summary.boostExitTheta = pm.boostExit.theta;
summary.boostExitOmega = pm.boostExit.omega;
summary.liftoffTime = pm.liftoff.time;
summary.liftoffX = pm.liftoff.x;
summary.liftoffVx = pm.liftoff.vx;
summary.liftoffVz = pm.liftoff.vz;
summary.liftoffTheta = pm.liftoff.theta;
summary.liftoffOmega = pm.liftoff.omega;
summary.liftoffTimeDelta = pm.liftoffTimeDelta;
summary.minClearance = pm.minClearance;
summary.minClearanceWindow = pm.minClearanceWindow;
summary.wallPeakX = pm.wallPeakX;
summary.wallPeakZ = pm.wallPeakZ;
summary.wallPeakFlightX = pm.wallPeakFlightX;
summary.wallPeakFlightZ = pm.wallPeakFlightZ;
summary.crossingClearanceFront = pm.crossing.clearance(1);
summary.crossingClearanceRear = pm.crossing.clearance(2);
summary.finishReached = pm.finishReached;
summary.absoluteSuccess = pm.absoluteSuccess;
summary.peakPowerTotal = pm.peakPowerTotal;
summary.landingTime = pm.landing.time;
summary.landingVx = pm.landing.vx;
summary.landingVz = pm.landing.vz;
summary.landingTheta = pm.landing.theta;
summary.landingOmega = pm.landing.omega;
end

function restoreProductionSelection()
tachikomaMultibodyControllerVariant('multibody');
tachikomaControllerParamOverrides([]);
end
