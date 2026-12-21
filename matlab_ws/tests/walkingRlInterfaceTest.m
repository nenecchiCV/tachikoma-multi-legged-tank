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
% Extreme attitude must trigger ESTOP and zero all commands.
state = struct('euler', [deg2rad(55); 0; 0], 'jointPosition', zeros(4, 3));
rawCmd = ones(12, 1) * 0.1;
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state);
verifyTrue(testCase, flags.estop, 'estop triggered');
verifyEqual(testCase, safe, zeros(12, 1), 'commands zeroed on estop');
end

function testSafetyLayerRateLimit(testCase)
% Commands changing faster than the rate limit must be limited.
state = struct('euler', [0; 0; 0], 'jointPosition', zeros(4, 3));
rawCmd = ones(12, 1) * 0.5;
prevCmd = zeros(12, 1);
[safe, flags] = applyWalkingSafetyLayer(rawCmd, state, ...
    'maxJointRate', 10.0, 'dt', 0.02, 'previousCommand', prevCmd);
maxExpected = 10.0 * 0.02;
verifyLessThanOrEqual(testCase, max(abs(safe - prevCmd)), maxExpected + 1e-12, 'rate limited');
verifyGreaterThan(testCase, flags.rateLimitCount, 0, 'rate limit counted');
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
