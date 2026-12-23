function vec = tachikomaWalkingScenarioVector(scenario)
%TACHIKOMAWALKINGSCENARIOVECTOR Pack walking closed-loop scenario parameters.
%   The walking MIL harness receives one fixed-layout vector (52 elements)
%   through a Simulink constant so parsim workers stay independent of base
%   workspace state. SCENARIO is a struct with optional fields; missing
%   values use the production defaults of issue #53. Profile types:
%     0 stand only, 1 GA1 roll steps, 2 GA1 pitch steps, 3 GA1 height steps,
%     4 GA2 forward, 5 GA2 lateral, 6 GA2 turn in place, 7 GA2 combined,
%     8 custom (uses the raw vx/vy/wz/duration fields as-is).

vec = zeros(52, 1);

profileType = scenarioValue(scenario, 'walkingProfile', 0.0);
if isstring(profileType) || ischar(profileType)
    profileType = profileTypeNumber(profileType);
end
vec(1) = 1.0;
vec(2) = profileType;
vec(3) = scenarioValue(scenario, 'tSettle', 1.0);
vec(4) = scenarioValue(scenario, 'tCommandStart', 3.0);

% Velocity command defaults follow the GA2 gate values of FR-02.
defaults = struct('vx', 0.0, 'vy', 0.0, 'wzDeg', 0.0, 'duration', 0.0);
switch round(profileType)
    case 4
        defaults = struct('vx', 0.10, 'vy', 0.0, 'wzDeg', 0.0, 'duration', 20.0);
    case 5
        defaults = struct('vx', 0.0, 'vy', 0.05, 'wzDeg', 0.0, 'duration', 20.0);
    case 6
        defaults = struct('vx', 0.0, 'vy', 0.0, 'wzDeg', 15.0, 'duration', 6.0);
    case 7
        defaults = struct('vx', 0.08, 'vy', 0.03, 'wzDeg', 8.0, 'duration', 12.0);
end
vec(5) = scenarioValue(scenario, 'vxCmd', defaults.vx);
vec(6) = scenarioValue(scenario, 'vyCmd', defaults.vy);
vec(7) = deg2rad(scenarioValue(scenario, 'wzCmdDeg', defaults.wzDeg));
vec(8) = scenarioValue(scenario, 'commandDuration', defaults.duration);
vec(9) = deg2rad(scenarioValue(scenario, 'rollAmpDeg', 10.0));
vec(10) = deg2rad(scenarioValue(scenario, 'pitchAmpDeg', 10.0));
vec(11) = scenarioValue(scenario, 'heightAmp', 0.03);
vec(12) = scenarioValue(scenario, 'poseStepDwell', 2.5);
vec(13) = scenarioValue(scenario, 'gaitStepHeight', 0.0);
vec(14) = scenarioValue(scenario, 'bodyHeightRef', 0.34);
vec(15) = scenarioValue(scenario, 'dutyFactor', 0.0);
vec(16) = scenarioValue(scenario, 'cyclePeriod', 1.5);
vec(17) = scenarioValue(scenario, 'plannerCorrectionGain', 6.0);
vec(18) = scenarioValue(scenario, 'stabilityMargin', 0.01);
vec(19) = scenarioValue(scenario, 'positionKpScale', 1.0);
vec(20) = scenarioValue(scenario, 'positionKdScale', 3.5);
vec(21) = scenarioValue(scenario, 'attitudeKpScale', 1.0);
vec(22) = scenarioValue(scenario, 'attitudeKdScale', 1.0);
vec(23) = scenarioValue(scenario, 'swingKpJointScale', 1.5);
vec(24) = scenarioValue(scenario, 'stanceKdJointScale', 1.0);
vec(25) = scenarioValue(scenario, 'wheelLockKp', 8.0);
vec(26) = scenarioValue(scenario, 'wheelLockKd', 0.05);
vec(27) = scenarioValue(scenario, 'wheelLockKi', 24.0);
vec(28) = scenarioValue(scenario, 'wheelPrelockSpeedKp', 0.30);
vec(29) = double(scenarioValue(scenario, 'useMeasuredContacts', 1.0));
vec(30) = scenarioValue(scenario, 'plannerRateHz', 100.0);
vec(31) = scenarioValue(scenario, 'forceRateHz', 500.0);
vec(32) = scenarioValue(scenario, 'estopAttitudeLimitDeg', 51.6);
vec(33) = scenarioValue(scenario, 'commandRampTime', 0.5);
vec(34) = scenarioValue(scenario, 'strideLength', 0.0);
vec(35) = scenarioValue(scenario, 'maxCorrectionSpeed', 0.0);
vec(36) = scenarioValue(scenario, 'mu', 0.0);
vec(37) = scenarioValue(scenario, 'maxRollingForce', 0.0);
vec(38) = scenarioValue(scenario, 'swingKdJointScale', 1.0);
vec(39) = scenarioValue(scenario, 'lateContactDescentRate', 0.0);
vec(40) = scenarioValue(scenario, 'stepHeightClearance', 0.0);
vec(41) = scenarioValue(scenario, 'initialYawDeg', 0.0);
vec(42) = scenarioValue(scenario, 'attitudeKiScale', 5.0);
vec(43) = scenarioValue(scenario, 'wheelLockIntegralLimit', 1.0);
vec(44) = scenarioValue(scenario, 'nominalNormalForceScale', 1.0);
vec(45) = scenarioValue(scenario, 'yawKpScale', 1.0);
vec(46) = scenarioValue(scenario, 'pitchShiftCoupling', 0.3);
vec(47) = scenarioValue(scenario, 'contactFusionLoadWeightScale', 1.0);
vec(48) = scenarioValue(scenario, 'horizontalPositionKpScale', 1.0);
vec(49) = scenarioValue(scenario, 'targetMarginScale', 0.0);
vec(50) = scenarioValue(scenario, 'swingSpeedReserve', 0.0);
vec(51) = scenarioValue(scenario, 'yawRateFeedbackGainScale', 0.0);
vec(52) = scenarioValue(scenario, 'velocityFeedbackGainScale', 0.0);
end

function value = scenarioValue(scenario, name, defaultValue)
if isstruct(scenario) && isfield(scenario, name) && ~isempty(scenario.(name))
    value = scenario.(name);
else
    value = defaultValue;
end
end

function n = profileTypeNumber(name)
key = lower(strrep(char(string(name)), '-', '_'));
switch key
    case 'stand'
        n = 0.0;
    case 'ga1_roll'
        n = 1.0;
    case 'ga1_pitch'
        n = 2.0;
    case 'ga1_height'
        n = 3.0;
    case 'ga2_forward'
        n = 4.0;
    case 'ga2_lateral'
        n = 5.0;
    case 'ga2_turn'
        n = 6.0;
    case 'ga2_combined'
        n = 7.0;
    case 'custom'
        n = 8.0;
    otherwise
        error('tachikomaWalkingScenarioVector:unknownProfile', ...
            'Unknown walking profile "%s".', key);
end
end
