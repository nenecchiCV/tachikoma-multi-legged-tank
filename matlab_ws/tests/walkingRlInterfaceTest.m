function tests = walkingRlInterfaceTest
%WALKINGRLINTERFACETEST Unit tests for the RL sim-to-sim interface (issue #52).
%   Validates MLP inference correctness against PyTorch reference outputs,
%   observation vector construction, joint ordering permutation, and the
%   safety layer wrapping.
tests = functiontests(localfunctions);
end

function testMLPInferenceMatchesPyTorch(testCase)
% MATLAB inference must match PyTorch within numerical precision for the
% exported standing policy weights.
policy = loadStandingPolicyMLP();
testData = jsondecode(fileread(fullfile(fileparts(mfilename('fullpath')), '..', 'rl', 'policy_test_vectors.json')));
inputs = testData.inputs;
outputs = testData.outputs;
verifyEqual(testCase, size(inputs, 2), 45, 'input dimension');
verifyEqual(testCase, size(outputs, 2), 12, 'output dimension');

maxErr = 0.0;
for i = 1:size(inputs, 1)
    obs = inputs(i, :).';
    expected = outputs(i, :).';
    actual = inferStandingPolicyMLP(policy, obs);
    maxErr = max(maxErr, max(abs(actual - expected)));
end
verifyLessThan(testCase, maxErr, 1e-5, 'inference matches PyTorch');
end

function testMLPArchitecture(testCase)
% Validate loaded weight matrix dimensions.
policy = loadStandingPolicyMLP();
verifyEqual(testCase, size(policy.W0), [128, 45], 'W0 shape');
verifyEqual(testCase, size(policy.W1), [128, 128], 'W1 shape');
verifyEqual(testCase, size(policy.W2), [12, 128], 'W2 shape');
verifyEqual(testCase, numel(policy.b0), 128, 'b0 length');
verifyEqual(testCase, numel(policy.b1), 128, 'b1 length');
verifyEqual(testCase, numel(policy.b2), 12, 'b2 length');
verifyEqual(testCase, policy.inputDim, 45, 'input dim');
verifyEqual(testCase, policy.outputDim, 12, 'output dim');
end

function testObservationVectorDimension(testCase)
% Observation must be exactly 45 elements in the correct ordering.
estOut = struct( ...
    'position', [0; 0; 0.34], ...
    'velocity', [0.1; 0; 0], ...
    'euler', [0.01; -0.005; 0.0], ...
    'gyroBody', [0.1; 0.05; 0.02]);
jointPos = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);
jointVel = zeros(4, 3);
lastAction = zeros(12, 1);
defaultPos = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);

obs = buildStandingObservation(estOut, jointPos, jointVel, lastAction, defaultPos);
verifyEqual(testCase, numel(obs), 45, 'observation dimension');

% joint pos rel should be zero when at default
jointPosRel = obs(10:21);
verifyEqual(testCase, jointPosRel, zeros(12, 1), 'AbsTol', 1e-12, 'zero rel pos at default');

% projected gravity should be [0;0;-1] for zero attitude
estOut.euler = [0; 0; 0];
obs = buildStandingObservation(estOut, jointPos, jointVel, lastAction, defaultPos);
verifyEqual(testCase, obs(7:9), [0; 0; -1], 'AbsTol', 1e-12, 'projected gravity at zero attitude');
end

function testObservationKneeArticulationConversion(testCase)
% Isaac observes thigh-relative knee angles: a hip-pitch deviation from the
% default posture must cancel out of the knee position deviation, because
% qRel = qAbs - qHipPitch is unchanged when both rotate together.
estOut = struct( ...
    'position', [0; 0; 0.34], ...
    'velocity', [0; 0; 0], ...
    'euler', [0; 0; 0], ...
    'gyroBody', [0; 0; 0]);
qNom = nominalJointPositions3D();
lastAction = zeros(12, 1);
obsRef = buildStandingObservation(estOut, qNom, zeros(4, 3), lastAction, qNom);
verifyEqual(testCase, obsRef(10:21), zeros(12, 1), 'AbsTol', 1e-12, 'zero rel at default');

% rotate every hip pitch by +2 deg while holding the thigh-relative knee
% angle fixed (knee absolute follows the pitch)
qMoved = qNom;
qMoved(:, 2) = qMoved(:, 2) + deg2rad(2);
qMoved(:, 3) = qMoved(:, 3) + deg2rad(2);
obs = buildStandingObservation(estOut, qMoved, zeros(4, 3), lastAction, qNom);
pitchRel = obs(14:17); % Isaac ordering: positions 10-13 roll, 14-17 pitch, 18-21 knee
kneeRel = obs(18:21);
verifyEqual(testCase, pitchRel, repmat(deg2rad(2), 4, 1), 'AbsTol', 1e-12, 'pitch deviation seen');
verifyEqual(testCase, kneeRel, zeros(4, 1), 'AbsTol', 1e-12, 'knee deviation cancels');

% thigh-relative knee velocity is qdAbs - qdHip: pure hip-pitch rate must
% not appear as knee motion in the observation
jointVel = zeros(4, 3);
jointVel(:, 2) = 0.3;
jointVel(:, 3) = 0.3;
obs = buildStandingObservation(estOut, qNom, jointVel, lastAction, qNom);
verifyEqual(testCase, obs(30:33), zeros(4, 1), 'AbsTol', 1e-12, 'knee rate cancels');
verifyEqual(testCase, obs(26:29), repmat(0.3, 4, 1), 'AbsTol', 1e-12, 'pitch rate seen');
end

function testJointOrderingPermutation(testCase)
% The permutation must correctly map between MATLAB and Isaac orderings.
P = jointOrderingIsaacLab('matlabToIsaac');
Pinv = jointOrderingIsaacLab('isaacToMatlab');
verifyEqual(testCase, P * Pinv, eye(12), 'AbsTol', 1e-15, 'permutation inverse');

% spot check: MATLAB index 1 (FL roll) → Isaac index 1
matlabVec = (1:12).';
isaacVec = P * matlabVec;
% FL roll (matlab 1) should stay at isaac 1
verifyEqual(testCase, isaacVec(1), 1.0, 'FL roll position');
% FR roll (matlab 4) should go to isaac 2
verifyEqual(testCase, isaacVec(2), 4.0, 'FR roll position');
% FL pitch (matlab 2) should go to isaac 5
verifyEqual(testCase, isaacVec(5), 2.0, 'FL pitch position');
% FL knee (matlab 3) should go to isaac 9
verifyEqual(testCase, isaacVec(9), 3.0, 'FL knee position');
end

function testSafetyLayerJointClamp(testCase)
% Commands exceeding joint limits must be clamped.
state = struct('euler', [0; 0; 0], 'jointPosition', zeros(4, 3));
rawCmd = zeros(12, 1);
% set FL roll beyond +45 deg limit
rawCmd(1) = deg2rad(60);
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state);
verifyLessThanOrEqual(testCase, safe(1), deg2rad(45), 'hip roll clamped');
verifyGreaterThan(testCase, flags.jointClampCount, 0, 'clamp counted');
verifyFalse(testCase, flags.estop, 'no estop for joint clamp');
end

function testSafetyLayerEstop(testCase)
% Extreme attitude must trigger ESTOP: hold the measured posture (never a
% zero position target, which would drive the knees out of range) and
% request zero effort from the execution layer.
jointPos = nominalJointPositions3D();
% leg 2 (front): flexion too small — qRel -10 deg violates the [-115,-25] deg
% front-knee range, so the hold must clamp it back to qRel -25 deg.
jointPos(2, 3) = jointPos(2, 2) - deg2rad(10);
state = struct('euler', [deg2rad(55); 0; 0], 'jointPosition', jointPos);
rawCmd = ones(12, 1) * 0.1;
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state);
verifyTrue(testCase, flags.estop, 'estop triggered');
verifyTrue(testCase, flags.zeroEffort, 'zero effort requested on estop');
expected = reshape(jointPos.', 12, 1);
expected(6) = jointPos(2, 2) - deg2rad(25);
verifyEqual(testCase, safe, expected, 'AbsTol', 1e-12, ...
    'estop holds the measured posture clamped into joint limits');
% every knee must satisfy its signed thigh-relative flexion range
for leg = 1:4
    qRel = safe((leg - 1) * 3 + 3) - safe((leg - 1) * 3 + 2);
    mag = abs(rad2deg(qRel));
    verifyGreaterThanOrEqual(testCase, mag, 25.0 - 1e-9, 'knee flexion lower bound');
    verifyLessThanOrEqual(testCase, mag, 115.0 + 1e-9, 'knee flexion upper bound');
end
end

function testSafetyLayerNominalHasNoZeroEffort(testCase)
state = struct('euler', [0; 0; 0], 'jointPosition', zeros(4, 3));
[~, flags] = applyWalkingSafetyLayer(zeros(12, 1), state);
verifyFalse(testCase, flags.estop, 'no estop at level attitude');
verifyFalse(testCase, flags.zeroEffort, 'effort kept at level attitude');
end

function testSafetyLayerRateLimitStaysInsideJointLimits(testCase)
% A rate-limited step from a previous command outside the limits (the zero
% default puts every knee at 0 rad flexion) must still end inside the joint
% limits, and the front/rear knee sign convention must be respected.
state = struct('euler', [0; 0; 0], 'jointPosition', zeros(4, 3));
rawCmd = reshape(nominalJointPositions3D().', 12, 1);
[safe, ~] = applyWalkingSafetyLayer(rawCmd, state, ...
    'previousCommand', zeros(12, 1));
for leg = 1:4
    qRel = safe((leg - 1) * 3 + 3) - safe((leg - 1) * 3 + 2);
    mag = abs(rad2deg(qRel));
    verifyGreaterThanOrEqual(testCase, mag, 25.0 - 1e-9, 'knee flexion lower bound');
    verifyLessThanOrEqual(testCase, mag, 115.0 + 1e-9, 'knee flexion upper bound');
end
% front knees flex negative, rear knees positive
verifyLessThan(testCase, safe(3) - safe(2), 0.0, 'front-left knee flexes negative');
verifyGreaterThan(testCase, safe(9) - safe(8), 0.0, 'rear-left knee flexes positive');
end

function testSafetyLayerRateLimit(testCase)
% Commands changing faster than the rate limit must be limited. Both the
% previous and raw commands are inside the joint limits so only the rate
% limiter acts.
state = struct('euler', [0; 0; 0], 'jointPosition', zeros(4, 3));
prevCmd = reshape(nominalJointPositions3D().', 12, 1);
rawCmd = prevCmd;
rawCmd(1) = prevCmd(1) + 0.5; % hip roll step beyond the 0.2 rad rate budget
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state, ...
    'maxJointRate', 10.0, 'dt', 0.02, 'previousCommand', prevCmd);
maxExpected = 10.0 * 0.02;
verifyLessThanOrEqual(testCase, abs(safe(1) - prevCmd(1)), maxExpected + 1e-12, 'rate limited');
verifyGreaterThan(testCase, flags.rateLimitCount, 0, 'rate limit counted');
end

function testSafetyLayerNominalCommandUnchanged(testCase)
% The nominal stance command is inside every limit and within the rate
% budget, so the safety layer must pass it through unchanged. This guards
% the per-leg knee sign convention: the front knee-absolute nominal is
% negative and must not be pulled toward positive angles.
qNom = nominalJointPositions3D();
state = struct('euler', [0; 0; 0], 'jointPosition', qNom);
rawCmd = reshape(qNom.', 12, 1);
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state, 'previousCommand', rawCmd);
verifyEqual(testCase, safe, rawCmd, 'AbsTol', 1e-12, 'nominal command unchanged');
verifyEqual(testCase, flags.jointClampCount, 0, 'no clamping at nominal');
end

function testControllerRefreshesTorqueAtPhysicsRate(testCase)
% Isaac evaluates the actuator PD every 5 ms physics step while the policy
% target is held for 20 ms.
[ctrl, estOut, meas] = standingControllerFixture();
dt = 0.0005;
torqueLog = zeros(16, 80);
policyTicks = false(1, 80);
for k = 1:80
    meas.jointPosition(1, 1) = 1e-4 * k; % moving encoder exposes each refresh
    [ctrl, torqueLog(:, k), info] = updateStandingRlController(ctrl, estOut, meas, dt);
    policyTicks(k) = info.policyUpdated;
end
verifyEqual(testCase, find(policyTicks), [1, 41], 'policy runs every 20 ms');
changes = find(any(diff(torqueLog, 1, 2) ~= 0, 1)) + 1;
verifyEqual(testCase, changes, 11:10:71, 'torque refreshes every 5 ms');
end

function testControllerEstopLatches(testCase)
% Recovering the attitude alone must not resume motion after an ESTOP.
[ctrl, estOut, meas] = standingControllerFixture();
estOut.euler = [deg2rad(60); 0; 0];
[ctrl, torque] = updateStandingRlController(ctrl, estOut, meas, 0.0005);
verifyTrue(testCase, ctrl.estopActive, 'estop declared');
verifyEqual(testCase, torque, zeros(16, 1), 'zero effort on estop');
estOut.euler = zeros(3, 1);
for k = 1:100
    [ctrl, torque, info] = updateStandingRlController(ctrl, estOut, meas, 0.0005);
    verifyEqual(testCase, torque, zeros(16, 1), 'zero effort stays latched');
    verifyTrue(testCase, info.estop, 'estop stays reported');
end
end

function [ctrl, estOut, meas] = standingControllerFixture()
ctrl = initStandingRlController();
estOut = struct('position', [0; 0; 0.34], 'velocity', zeros(3, 1), 'euler', zeros(3, 1));
meas = struct('imuGyro', zeros(3, 1), 'jointPosition', nominalJointPositions3D(), ...
    'jointVelocity', zeros(4, 3), 'wheelSpeed', zeros(4, 1));
end

function testPolicyProducesReasonableOutput(testCase)
% For a nominal standing observation, the policy output should be finite
% and bounded (not NaN or Inf).
policy = loadStandingPolicyMLP();
estOut = struct( ...
    'position', [0; 0; 0.34], ...
    'velocity', [0; 0; 0], ...
    'euler', [0; 0; 0], ...
    'gyroBody', [0; 0; 0]);
jointPos = repmat([0, deg2rad(15), deg2rad(55)], 4, 1);
jointVel = zeros(4, 3);
lastAction = zeros(12, 1);
defaultPos = jointPos;

obs = buildStandingObservation(estOut, jointPos, jointVel, lastAction, defaultPos);
action = inferStandingPolicyMLP(policy, obs);
verifyTrue(testCase, all(isfinite(action)), 'finite action');
verifyLessThan(testCase, max(abs(action)), 10.0, 'bounded action');
end
