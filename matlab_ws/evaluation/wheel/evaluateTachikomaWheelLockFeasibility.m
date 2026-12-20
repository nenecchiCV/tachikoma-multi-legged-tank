function result = evaluateTachikomaWheelLockFeasibility(options)
%EVALUATETACHIKOMAWHEELLOCKFEASIBILITY Evaluate powered wheel position hold.
%   The static force bound is intentionally conservative: for roll/pitch
%   attitudes up to +/-10 deg, the full tangential gravity component
%   M*g*sin(10 deg) is allowed to concentrate in one wheel. Equal four-wheel
%   sharing is reported as the nominal case. This bounds load-transfer
%   uncertainty without requiring a full walking-force allocator.

arguments
    options.mass (1, 1) double = tachikomaSkeletonParams().massBudget.fullMassTarget
    options.gravity (1, 1) double = 9.80665
    options.attitudeLimitDeg (1, 1) double = 10.0
    options.duration (1, 1) double = 1.50
    options.flatDriftLimit (1, 1) double = 0.012
    options.slopeDriftLimit (1, 1) double = 0.016
end

lock = tachikomaWheelLockParams();
totalTangential = options.mass * options.gravity * sind(options.attitudeLimitDeg);
meanWheelForce = totalTangential / 4.0;
caseDefs = [ ...
    struct('name', "tilt10_equal_share", 'force', meanWheelForce, ...
    'driftLimit', options.flatDriftLimit, ...
    'description', "10 deg attitude bound, evenly shared by four locked wheels"); ...
    struct('name', "tilt10_single_wheel_concentration", 'force', totalTangential, ...
    'driftLimit', options.flatDriftLimit, ...
    'description', "10 deg attitude bound concentrated in one wheel"); ...
    struct('name', "continuous_qp_boundary", 'force', lock.rollingContinuousForce, ...
    'driftLimit', options.slopeDriftLimit, ...
    'description', "continuous-force boundary exported to the contact-force QP")];

cases = repmat(struct(), 1, numel(caseDefs));
for k = 1:numel(caseDefs)
    sim = simulateTachikomaWheelLockHold(caseDefs(k).force, duration=options.duration);
    torqueDemand = caseDefs(k).force * lock.wheelRadius;
    torqueDemandWithFriction = max(abs(torqueDemand) - lock.coulombFriction, 0.0);
    cases(k).name = caseDefs(k).name;
    cases(k).description = caseDefs(k).description;
    cases(k).rollingForce = caseDefs(k).force;
    cases(k).torqueDemand = torqueDemand;
    cases(k).torqueDemandWithCoulombAssist = torqueDemandWithFriction;
    cases(k).continuousTorqueMargin = lock.continuousTorque - torqueDemand;
    cases(k).continuousTorqueMarginWithCoulombAssist = ...
        lock.continuousTorque + lock.coulombFriction - torqueDemand;
    cases(k).driftLimit = caseDefs(k).driftLimit;
    cases(k).maxAbsDrift = sim.maxAbsDrift;
    cases(k).finalAbsDrift = sim.finalAbsDrift;
    cases(k).steadyTorque = sim.steadyTorque;
    cases(k).maxAbsTorque = sim.maxAbsTorque;
    cases(k).steadyCurrentEstimate = sim.steadyCurrentEstimate;
    cases(k).steadyCopperPowerEstimate = sim.steadyCopperPowerEstimate;
    cases(k).steadyCopperPowerRange = sim.steadyCopperPowerRange;
    cases(k).heatEnergy60sEstimate = sim.steadyCopperPowerEstimate * 60.0;
    cases(k).driftPass = sim.maxAbsDrift <= caseDefs(k).driftLimit + 1e-12;
    cases(k).continuousTorquePass = torqueDemand <= lock.continuousTorque + 1e-12;
    cases(k).simulation = sim;
end

postureRollDeg = [-10, 0, 10];
posturePitchDeg = [-10, 0, 10];
posture = repmat(struct('rollDeg', 0, 'pitchDeg', 0, ...
    'boundingRollingForce', 0, 'boundingTorque', 0, 'continuousPass', false, ...
    'staticFeasible', false, 'solutionMaxRollingForce', 0.0, 'minNormalForce', 0.0), 9, 1);
row = 0;
for roll = postureRollDeg
    for pitch = posturePitchDeg
        row = row + 1;
        % Use the conservative attitude bound for every nonzero posture. At
        % zero attitude the ideal minimum rolling force is zero, but the same
        % 10 deg bound remains the verification disturbance margin.
        magnitude = max(abs(roll), abs(pitch));
        if magnitude == 0
            force = 0.0;
        else
            force = totalTangential;
        end
        staticSolution = computeTachikomaWheelLockStaticPosture(0.34, roll, pitch, ...
            mass=options.mass, gravity=options.gravity, ...
            maxRollingForce=lock.rollingContinuousForce);
        posture(row).rollDeg = roll;
        posture(row).pitchDeg = pitch;
        posture(row).boundingRollingForce = force;
        posture(row).boundingTorque = force * lock.wheelRadius;
        posture(row).continuousPass = posture(row).boundingTorque <= lock.continuousTorque + 1e-12;
        posture(row).staticFeasible = staticSolution.feasible;
        posture(row).solutionMaxRollingForce = staticSolution.maxAbsRollingForce;
        posture(row).minNormalForce = min(staticSolution.normalForce);
    end
end

allCasesPassed = all([cases.driftPass]) && all([cases.continuousTorquePass]);
allPosturesPassed = all([posture.continuousPass]) && all([posture.staticFeasible]);

result = struct();
result.mass = options.mass;
result.gravity = options.gravity;
result.attitudeLimitDeg = options.attitudeLimitDeg;
result.totalTangentialForceAtLimit = totalTangential;
result.meanWheelForceAtLimit = meanWheelForce;
result.lock = lock;
result.cases = cases;
result.posture = posture;
result.passed = allCasesPassed && allPosturesPassed;
result.brakeRequiredForPoweredHold = ~result.passed;
result.brakeDecision = "通電位置保持では不要";
if result.brakeRequiredForPoweredHold
    result.brakeDecision = "力またはドリフト要求を緩めない限り必要";
end
result.brakeNote = "This decision covers powered position hold only. An unpowered parking brake remains a separate safety/architecture decision and is not justified by these results.";
end
