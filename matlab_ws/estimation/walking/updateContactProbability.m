function [cpState, out] = updateContactProbability(cpState, meas, gaitInfo, dt)
%UPDATECONTACTPROBABILITY Probabilistic per-leg contact estimation.
%   Log-odds Bayesian filtering of the contact hypothesis with gait-phase
%   aware priors, in the spirit of the Bledt 2018 / Camurri 2017 contact
%   fusion. Two measurement channels are fused: the foot normal-force load
%   (primary, since the vehicle carries contact load sensors) and the
%   leg-kinematic vertical velocity consistency — a stationary foot in
%   contact cannot sustain a world vertical speed, so strong downward foot
%   motion is evidence against contact. The generalized-momentum-observer
%   channel of the reference literature is intentionally substituted by the
%   load channel because this platform measures contact forces directly; the
%   fusion structure is unchanged.
%
%   GAITINFO carries scheduledContact (4x1), swingProgress (4x1), and
%   timeToSwingEnd/timeToSwingStart (4x1) from the gait scheduler. Outputs
%   include the probability, the fused binary contact, and the early/late
%   contact events required by the swing controller (issue #49/#51).

if ~isfield(cpState, 'logOdds')
    error('updateContactProbability:missingState', 'initialize with initContactProbability.');
end

out = struct();
out.probability = zeros(4, 1);
out.contact = false(4, 1);
out.earlyContact = false(4, 1);
out.lateContact = false(4, 1);
out.expectedContact = gaitInfo.scheduledContact(:);

for leg = 1:4
    % --- prediction toward the gait-phase prior ---------------------------
    if gaitInfo.scheduledContact(leg)
        prior = 0.90;
        rate = cpState.priorRateStance;
    else
        prior = 0.10;
        rate = cpState.priorRateSwing;
    end
    % Near the scheduled touchdown the prior relaxes toward neutral so the
    % measurement dominates the exact event timing.
    if ~gaitInfo.scheduledContact(leg) && isfield(gaitInfo, 'timeToSwingEnd') && ...
            gaitInfo.swingProgress(leg) > 0.8
        prior = 0.50;
    end
    priorLogOdds = log(prior / (1 - prior));
    cpState.logOdds(leg) = cpState.logOdds(leg) + ...
        (priorLogOdds - cpState.logOdds(leg)) * min(rate * dt, 1.0);

    % --- measurement update in log-odds form -------------------------------
    % Explicit Gaussian likelihoods per channel; the per-sample log
    % likelihood ratio integrates directly without rate scaling.
    load = max(meas.footNormalForce(leg), 0.0);
    llrLoad = logGaussianRatio(load, cpState.loadMeanContact, cpState.loadSigmaContact, ...
        cpState.loadMeanAir, cpState.loadSigmaAir);
    if isfield(meas, 'footVerticalSpeed')
        vz = meas.footVerticalSpeed(leg);
        % Contact anchors the foot in the world, so sustained vertical speed
        % is evidence against contact; small speed is weak positive evidence.
        llrSpeed = logGaussianRatio(abs(vz), 0.0, cpState.verticalSpeedSigmaContact, ...
            cpState.verticalSpeedMeanAir, cpState.verticalSpeedSigmaAir);
    else
        llrSpeed = 0.0;
    end
    cpState.logOdds(leg) = cpState.logOdds(leg) + ...
        cpState.loadWeight * llrLoad + cpState.verticalSpeedWeight * llrSpeed;
    cpState.logOdds(leg) = min(max(cpState.logOdds(leg), -cpState.maxLogOdds), cpState.maxLogOdds);

    probability = 1.0 / (1.0 + exp(-cpState.logOdds(leg)));
    out.probability(leg) = probability;
    out.contact(leg) = probability >= cpState.contactThresholdHigh || ...
        (cpState.binaryContact(leg) && probability >= cpState.contactThresholdLow);
    cpState.binaryContact(leg) = out.contact(leg);

    % --- early/late contact events ----------------------------------------
    if out.contact(leg) && ~gaitInfo.scheduledContact(leg) && gaitInfo.swingProgress(leg) < 0.9
        out.earlyContact(leg) = true;
    end
    if ~out.contact(leg) && ~gaitInfo.scheduledContact(leg) && gaitInfo.swingProgress(leg) >= 1.0
        out.lateContact(leg) = true;
    end
end
end

function llr = logGaussianRatio(x, mu1, sigma1, mu0, sigma0)
%LOGGAUSSIANRATIO log N(x; mu1, s1) - log N(x; mu0, s0), bounded.
z1 = (x - mu1) / max(sigma1, 1e-9);
z0 = (x - mu0) / max(sigma0, 1e-9);
llr = -0.5 * (z1^2 - z0^2) + log(max(sigma0, 1e-9) / max(sigma1, 1e-9));
llr = min(max(llr, -8.0), 8.0);
end
