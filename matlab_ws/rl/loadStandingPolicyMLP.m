function policy = loadStandingPolicyMLP(jsonPath)
%LOADSTANDINGPOLICYMLP Load exported PyTorch MLP weights for MATLAB inference.
%   Reads the JSON export produced from the rsl_rl checkpoint. Returns a
%   struct with weight matrices, biases, architecture metadata, and the
%   activation function handle. The forward pass is:
%       h1 = elu(W0*x + b0);  h2 = elu(W1*h1 + b1);  action = W2*h2 + b2
%   matching the PyTorch nn.Sequential(Linear, ELU, Linear, ELU, Linear)
%   used by rsl_rl.

arguments
    jsonPath (1, :) char = fullfile(fileparts(mfilename('fullpath')), 'standing_policy_mlp.json')
end

% JSON parsing is expensive inside a 2 kHz interpreted Simulink loop, so the
% parsed weights are cached per path. run_tachikoma_rl_standing clears this
% cache before each run so a re-exported policy is always picked up.
persistent cache
if isempty(cache)
    cache = containers.Map();
end
if isKey(cache, jsonPath)
    policy = cache(jsonPath);
    return;
end

raw = jsondecode(fileread(jsonPath));
policy = struct();
policy.inputDim = raw.architecture.input_dim;
policy.hiddenDims = raw.architecture.hidden_dims;
policy.outputDim = raw.architecture.output_dim;
policy.activation = raw.architecture.activation;

% layer weights — PyTorch stores weight as [out, in], we keep the same
% convention so the forward pass is W*x + b with x column vector.
% MATLAB jsondecode converts dots in JSON keys to underscores.
policy.W0 = raw.weights.actor_0_weight;
policy.b0 = raw.weights.actor_0_bias(:);
policy.W1 = raw.weights.actor_2_weight;
policy.b1 = raw.weights.actor_2_bias(:);
policy.W2 = raw.weights.actor_4_weight;
policy.b2 = raw.weights.actor_4_bias(:);
policy.std = raw.weights.std(:);

policy.actionScale = raw.metadata.action_scale;
policy.observationTerms = raw.metadata.observation_terms;
policy.sourceFile = raw.metadata.source;

% validate dimensions
assert(size(policy.W0, 2) == policy.inputDim, 'W0 input dim mismatch');
assert(size(policy.W0, 1) == policy.hiddenDims(1), 'W0 output dim mismatch');
assert(size(policy.W1, 2) == policy.hiddenDims(1), 'W1 input dim mismatch');
assert(size(policy.W1, 1) == policy.hiddenDims(2), 'W1 output dim mismatch');
assert(size(policy.W2, 2) == policy.hiddenDims(2), 'W2 input dim mismatch');
assert(size(policy.W2, 1) == policy.outputDim, 'W2 output dim mismatch');

if strcmp(policy.activation, 'elu')
    policy.activationFn = @(x) x .* (x > 0) + (exp(x) - 1) .* (x <= 0);
else
    error('loadStandingPolicyMLP:unsupportedActivation', ...
        'activation "%s" not supported', policy.activation);
end

cache(jsonPath) = policy;
end
