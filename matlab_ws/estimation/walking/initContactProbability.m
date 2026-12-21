function cpState = initContactProbability(options)
%INITCONTACTPROBABILITY Parameters and state of the contact fusion filter.
%   Defaults are sized for the 1 kHz torque-loop rate: the per-sample
%   evidence is scaled so the load channel dominates within a few
%   milliseconds, while the gait-phase prior mean-reversion keeps the filter
%   honest when feet are airborne for a long time.

arguments
    options.loadMeanContact (1, 1) double = 15.0
    options.loadSigmaContact (1, 1) double = 7.0
    options.loadMeanAir (1, 1) double = 0.6
    options.loadSigmaAir (1, 1) double = 1.2
    options.loadWeight (1, 1) double = 0.20
    options.verticalSpeedSigmaContact (1, 1) double = 0.03
    options.verticalSpeedMeanAir (1, 1) double = 0.25
    options.verticalSpeedSigmaAir (1, 1) double = 0.20
    options.verticalSpeedWeight (1, 1) double = 0.02
    options.priorRateStance (1, 1) double = 1.5
    options.priorRateSwing (1, 1) double = 3.0
    options.maxLogOdds (1, 1) double = 8.0
    options.contactThresholdHigh (1, 1) double = 0.75
    options.contactThresholdLow (1, 1) double = 0.45
end

cpState = struct();
cpState.logOdds = zeros(4, 1);
cpState.binaryContact = true(4, 1);
cpState.loadMeanContact = options.loadMeanContact;
cpState.loadSigmaContact = options.loadSigmaContact;
cpState.loadMeanAir = options.loadMeanAir;
cpState.loadSigmaAir = options.loadSigmaAir;
cpState.loadWeight = options.loadWeight;
cpState.verticalSpeedSigmaContact = options.verticalSpeedSigmaContact;
cpState.verticalSpeedMeanAir = options.verticalSpeedMeanAir;
cpState.verticalSpeedSigmaAir = options.verticalSpeedSigmaAir;
cpState.verticalSpeedWeight = options.verticalSpeedWeight;
cpState.priorRateStance = options.priorRateStance;
cpState.priorRateSwing = options.priorRateSwing;
cpState.maxLogOdds = options.maxLogOdds;
cpState.contactThresholdHigh = options.contactThresholdHigh;
cpState.contactThresholdLow = options.contactThresholdLow;
end
