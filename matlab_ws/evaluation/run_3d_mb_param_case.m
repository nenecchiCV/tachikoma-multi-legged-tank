function [summary, pm] = run_3d_mb_param_case(seed, tEnd, overrides)
%RUN_3D_MB_PARAM_CASE Run one 3-D multibody simulation and return compact metrics.
%   The raw Simscape logs stay local to the worker/function scope; callers
%   receive only the scalar summary and compact phase-metric evidence.
%   OVERRIDES is a struct of experiment-only controller parameter overrides.
%   Production validation passes an empty struct so the persistent override
%   store stays cleared by the cleanup restore.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3 || isempty(overrides), overrides = struct(); end

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','control','control/mode','evaluation','simulink','simulink/multibody'}
    addpath(fullfile(rootDir, rel{1}));
end

cleanup = onCleanup(@() tachikomaControllerParamOverrides([]));
tachikomaControllerParamOverrides(overrides);
result = run_tachikoma_3d_mb(seed, tEnd);
pm = result.phaseMetrics;
summary = struct();
summary.seed = seed;
summary.tEnd = tEnd;
summary.overrides = overrides;
summary.modeEnd = pm.modeEnd;
summary.bodyXEnd = result.summary.bodyXEnd;
summary.bodyHeightEnd = result.summary.bodyHeightEnd;
summary.bodyLateralEnd = result.summary.bodyLateralEnd;
summary.finishReached = pm.finishReached;
summary.finishTime = pm.finishTime;
summary.liftoffTime = pm.liftoffTime;
summary.liftoffX = pm.liftoff.x;
summary.liftoffVx = pm.liftoff.vx;
summary.liftoffVz = pm.liftoff.vz;
summary.liftoffTheta = pm.liftoff.theta;
summary.liftoffOmega = pm.liftoff.omega;
summary.liftoffRoll = pm.liftoff.roll;
summary.liftoffYaw = pm.liftoff.yaw;
summary.landingTime = pm.landingTime;
summary.landingVx = pm.landing.vx;
summary.landingVz = pm.landing.vz;
summary.landingTheta = pm.landing.theta;
summary.landingOmega = pm.landing.omega;
summary.landingRoll = pm.landing.roll;
summary.landingYaw = pm.landing.yaw;
summary.minClearance = pm.minClearance;
summary.minClearanceFront = pm.minClearanceFront;
summary.minClearanceRear = pm.minClearanceRear;
summary.minClearanceWindow = pm.minClearanceWindow;
summary.wallPeakX = pm.wallPeakX;
summary.wallPeakZ = pm.wallPeakZ;
summary.wallPeakFlightX = pm.wallPeakFlightX;
summary.maxAbsRoll = pm.maxAbsRoll;
summary.maxAbsPitch = pm.maxAbsPitch;
summary.maxAbsYaw = pm.maxAbsYaw;
summary.maxAbsRollPostLanding = pm.maxAbsRollPostLanding;
summary.maxAbsYawPostLanding = pm.maxAbsYawPostLanding;
summary.rollEnd = pm.rollEnd;
summary.pitchEnd = pm.pitchEnd;
summary.yawEnd = pm.yawEnd;
summary.peakJointTorque = pm.peakJointTorque;
summary.peakJointPower = pm.peakJointPower;
summary.peakPowerTotal = pm.peakPowerTotal;
end
