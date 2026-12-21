function action = inferStandingPolicyMLP(policy, observation)
%INFERSTANDINGPOLICYMLP Forward pass through the exported standing policy MLP.
%   OBSERVATION is the 45-dimensional policy observation vector. ACTION is
%   the 12-dimensional joint position offset in the MIT action convention
%   (before scaling by actionScale). The forward pass matches the PyTorch
%   architecture exactly: Linear → ELU → Linear → ELU → Linear.

arguments
    policy struct
    observation (45, 1) double
end

act = policy.activationFn;
h1 = act(policy.W0 * observation + policy.b0);
h2 = act(policy.W1 * h1 + policy.b1);
action = policy.W2 * h2 + policy.b2;
end
