function [ctrl, u, info] = updateFrameController(ctrl, est, dt, p, cp)
%UPDATEFRAMECONTROLLER Mode-switching step-jump controller.
%   The controller receives only the estimator output. No plant truth enters
%   this function.

ctrl.tMode = ctrl.tMode + dt;

% Mode transitions.
switch ctrl.mode
    case cp.modeDrive
        launchTrigger = est.stepDist < cp.triggerDist;
        if isfield(cp, 'useEdgeTimeTrigger') && cp.useEdgeTimeTrigger && ...
                isfield(est, 'footEdgeDistance') && any(isfinite(est.footEdgeDistance(1:2)))
            frontEdgeDistance = min(est.footEdgeDistance(1:2));
            edgeTime = frontEdgeDistance / max(est.vx, 0.30);
            pitchRateNorm = tanh(est.omega / 0.5);
            edgeTimeLimit = cp.triggerEdgeTime + cp.triggerPitchRateTimeGain * pitchRateNorm;
            edgeTimeLimit = min(max(edgeTimeLimit, 0.42), 0.58);
            launchTrigger = edgeTime < edgeTimeLimit;
        end
        if est.calibrated && est.stepKnown && launchTrigger && est.vx > 0.6
            ctrl = enterMode(ctrl, cp.modeCrouch);
        end

    case cp.modeCrouch
        crouchReached = est.meanLen < cp.zCrouch + 0.012;
        if crouchReached || ctrl.tMode > cp.crouchTimeout
            ctrl = enterMode(ctrl, cp.modeBoost);
        end

    case cp.modeBoost
        airborne = ~est.anyContact && est.airTime > 0.015;
        fullyExtended = est.meanLen > p.legMax - 0.008;
        if airborne || fullyExtended || ctrl.tMode > cp.boostTimeout
            ctrl = enterMode(ctrl, cp.modeFlight);
        end

    case cp.modeFlight
        if ctrl.tMode > cp.minFlightTime && est.anyContact
            ctrl = enterMode(ctrl, cp.modeLand);
            ctrl.zGround = est.stepHeight;
            ctrl.relXLandFront = est.relX(1);
            ctrl.relXLandRear = est.relX(2);
            ctrl.relXLand = mean(est.relX);
        end

    case cp.modeLand
        stable = ctrl.tMode > cp.landSettleTime && est.bothContacts && ...
            abs(est.vz) < 0.25 && abs(est.theta) < 0.08;
        if stable
            ctrl = enterMode(ctrl, cp.modeFinish);
            ctrl.finishTime = NaN;
        end

    otherwise
        % FINISH and FAULT are terminal for this scenario.
end

% Safety supervisor. A large estimated pitch or height excursion indicates a
% failed jump; commands are inhibited rather than driving harder.
if ctrl.mode ~= cp.modeFault && ctrl.mode ~= cp.modeFinish
    if abs(est.theta) > cp.maxAbsPitch
        ctrl = enterMode(ctrl, cp.modeFault);
        ctrl.faultReason = "estimated pitch limit";
    elseif est.z < 0.10 || est.z > 1.5
        ctrl = enterMode(ctrl, cp.modeFault);
        ctrl.faultReason = "estimated height limit";
    end
end

% Mode-specific references.
zNominal = p.legNom;
thetaRef = 0.0;
vDesTarget = 0.0;
zRef = ctrl.zGround + zNominal;
azMin = cp.azMinDrive;
azMax = cp.azMaxDrive;

switch ctrl.mode
    case cp.modeDrive
        zRef = zNominal;
        if isfield(cp, 'driveHeight') && cp.driveHeight > 0.0
            rampTime = 1.0;
            if isfield(cp, 'driveHeightRampTime') && cp.driveHeightRampTime > 0.0
                rampTime = cp.driveHeightRampTime;
            end
            sHeight = min(max(ctrl.tMode / rampTime, 0), 1);
            heightBlend = 0.5 * (1 - cos(pi * sHeight));
            zRef = zNominal + (cp.driveHeight - zNominal) * heightBlend;
        end
        if est.calibrated
            vDesTarget = cp.vDrive;
            if isfield(cp, 'driveProfileEnable') && cp.driveProfileEnable
                % Profile times are measured from completion of the fixed
                % 0.25 s estimator calibration. Hold the end values outside
                % the four-point profile instead of linearly extrapolating.
                tau = max(0.0, ctrl.tMode - 0.25);
                tp = cp.driveProfileTime(:);
                vp = cp.driveProfileSpeed(:);
                if tau <= tp(1)
                    vDesTarget = vp(1);
                elseif tau >= tp(end)
                    vDesTarget = vp(end);
                else
                    segment = find(tau < tp(2:end), 1, 'first');
                    if isempty(segment)
                        vDesTarget = vp(end);
                    else
                        span = max(tp(segment + 1) - tp(segment), 1e-9);
                        sProfile = min(max((tau - tp(segment)) / span, 0), 1);
                        profileBlend = 0.5 * (1 - cos(pi * sProfile));
                        vDesTarget = vp(segment) + (vp(segment + 1) - vp(segment)) * profileBlend;
                    end
                end
            end
        else
            vDesTarget = 0.0;
        end

    case cp.modeCrouch
        s = min(max(ctrl.tMode / cp.crouchTime, 0), 1);
        zRef = zNominal + (cp.zCrouch - zNominal) * 0.5 * (1 - cos(pi * s));
        vDesTarget = cp.vJump;
        thetaRef = cp.crouchPitchTarget;
        azMin = cp.azMinCrouch;
        azMax = cp.azMaxCrouch;

    case cp.modeBoost
        zRef = cp.zCrouch;
        vDesTarget = cp.vJump;
        thetaRef = cp.boostPitchTarget;

    case cp.modeFlight
        zRef = ctrl.zGround + zNominal;
        vDesTarget = cp.flightSpeedTarget;

    case cp.modeLand
        if ctrl.tMode < cp.landAbsorbTime
            zRef = ctrl.zGround + cp.landAbsorbLen;
        else
            s = min((ctrl.tMode - cp.landAbsorbTime) / 0.25, 1);
            zRef = ctrl.zGround + cp.landAbsorbLen + ...
                (zNominal - cp.landAbsorbLen) * 0.5 * (1 - cos(pi * s));
        end
        if ctrl.tMode < cp.landSpeedHoldTime
            vDesTarget = cp.vLand;
        else
            vDesTarget = cp.vLandFinal;
        end
        thetaRef = cp.landPitchTarget;
        azMin = cp.azMinLand;
        azMax = cp.azMaxLand;

    case cp.modeFinish
        zRef = ctrl.zGround + zNominal;
        vDesTarget = 0.0;

    case cp.modeFault
        zRef = ctrl.zGround + zNominal;
        vDesTarget = 0.0;
end

if vDesTarget >= ctrl.vDes
    vDesRate = cp.vDesAccelMax;
else
    vDesRate = cp.vDesDecelMax;
end
vDesDelta = vDesTarget - ctrl.vDes;
vDesDelta = min(max(vDesDelta, -vDesRate * dt), vDesRate * dt);
vDes = ctrl.vDes + vDesDelta;

ctrl.zRef = zRef;
ctrl.vDes = vDes;
ctrl.thetaRef = thetaRef;

% Wheel traction speed control, distributed to contacting wheel pairs. It is
% computed before the leg-force split because traction at ground level adds
% a nose-up pitch moment of z * fwTotal about the body CoM that the stance
% distribution must absorb.
speedError = vDes - est.vx;
wheelIntNext = ctrl.wheelInt + speedError * dt;
wheelIntNext = min(max(wheelIntNext, -cp.wheelIntMax), cp.wheelIntMax);
wheelLossScale = ctrl.wheelLossScale;
frictionFFScale = deadbandedWheelLossScale(wheelLossScale, cp);
frictionFF = cp.wheelFrictionFFGain * frictionFFScale * ...
    (cp.wheelCoulombForceTotal * tanh(vDes / 0.02) + cp.wheelViscousForceTotal * est.vx);
fwUnsat = cp.wheelKp * speedError + cp.wheelKi * wheelIntNext + frictionFF;
fwTotal = min(max(fwUnsat, -cp.wheelForceTotalMax), cp.wheelForceTotalMax);
if abs(fwUnsat) <= cp.wheelForceTotalMax || speedError * fwUnsat <= 0.0
    ctrl.wheelInt = wheelIntNext;
end
if ctrl.mode == cp.modeBoost
    % During boost only the rear wheel stays loaded; large traction
    % commands there convert into a nose-up pitch kick with no stance
    % authority left to absorb it, so cap the requested force.
    fwTotal = min(max(fwTotal, -cp.jumpWheelForceMax), cp.jumpWheelForceMax);
end
if ctrl.mode == cp.modeFlight || ctrl.mode == cp.modeFault
    fwTotal = 0.0;
    ctrl.wheelInt = 0.0;
end

if ctrl.mode == cp.modeDrive && est.bothContacts && est.calibrated && ...
        ctrl.tMode >= cp.wheelLossEstimateMinTime && ...
        abs(speedError) < 0.25 && est.vx > 0.5
    nominalLoss = modeledWheelLoss(est.vx, cp);
    if abs(nominalLoss) >= 2.0
        referenceAccel = vDesDelta / max(dt, 1e-9);
        inertiaForce = p.mBody * referenceAccel;
        instantScale = (fwTotal - inertiaForce) / nominalLoss;
        instantScale = min(max(instantScale, 0.40), 2.50);
        alpha = min(1.0, dt / 0.15);
        ctrl.wheelLossScale = ctrl.wheelLossScale + ...
            alpha * (instantScale - ctrl.wheelLossScale);
        ctrl.wheelLossScale = min(max(ctrl.wheelLossScale, 0.40), 2.50);
    end
end
wheelLossScale = ctrl.wheelLossScale;

contactWeights = double(est.contact(:));
if sum(contactWeights) < 0.5
    contactWeights = [0.5; 0.5];
else
    contactWeights = contactWeights / sum(contactWeights);
end
fwf = fwTotal * contactWeights(1);
fwr = fwTotal * contactWeights(2);
% Traction only acts on wheels that touch the ground; the pitch-moment
% feedforward therefore uses the contact-weighted share of fwTotal.
fwPitch = fwf * double(est.contact(1)) + fwr * double(est.contact(2));
contactWheelFraction = mean(double(est.contact(:)));
tractionLoss = contactWheelFraction * deadbandedWheelLossScale(wheelLossScale, cp) * modeledWheelLoss(est.vx, cp);
fwPitchForMoment = fwPitch - tractionLoss;

% Vertical leg-force generation.
if ctrl.mode == cp.modeFlight
    [pf, pr, rDes, rRateDes] = flightLegForces(ctrl, est, p, cp);
else
    if ctrl.mode == cp.modeBoost
        [pf, pr] = boostLegForces(est, p, cp, fwPitchForMoment);
    elseif ctrl.mode == cp.modeFault
        pf = 0.0;
        pr = 0.0;
    else
        pitchKpUse = cp.pitchKp;
        pitchKdUse = cp.pitchKd;
        if ctrl.mode == cp.modeLand
            pitchKpUse = cp.landPitchKp;
            pitchKdUse = cp.landPitchKd;
        end
        [pf, pr] = stanceLegForces(est, p, cp, zRef, thetaRef, azMin, azMax, fwPitchForMoment, pitchKpUse, pitchKdUse);
    end
    rDes = [NaN; NaN];
    rRateDes = [NaN; NaN];
end

% Horizontal foot positioning through leg force.
relXRateDesFront = 0.0;
relXRateDesRear = 0.0;
if ctrl.mode == cp.modeFlight
    kpSwing = cp.swingKpFlight;
    kdSwing = cp.swingKdFlight;
    % Rise first with the feet nearly below the hips, then swing them
    % forward for rear-foot clearance. This sequencing avoids pushing the
    % front wheel into the riser before sufficient height is available.
    footHoldTime = cp.flightFootHoldTime;
    footSwingTime = cp.flightFootForwardEndTime - cp.flightFootHoldTime;
    if ctrl.tMode < footHoldTime
        s = ctrl.tMode / footHoldTime;
        blend = 0.5 * (1 - cos(pi * s));
        blendRate = 0.5 * pi * sin(pi * s) / footHoldTime;
        relXDesFront = cp.jumpFootBackFront * (1 - blend);
        relXDesRear = cp.jumpFootBackRear * (1 - blend);
        relXRateDesFront = -cp.jumpFootBackFront * blendRate;
        relXRateDesRear = -cp.jumpFootBackRear * blendRate;
    elseif ctrl.tMode < cp.flightFootForwardEndTime
        s = (ctrl.tMode - footHoldTime) / footSwingTime;
        blend = 0.5 * (1 - cos(pi * s));
        blendRate = 0.5 * pi * sin(pi * s) / footSwingTime;
        relXDesFront = cp.flightFootForward * blend;
        relXDesRear = cp.flightFootForwardRear * blend;
        relXRateDesFront = cp.flightFootForward * blendRate;
        relXRateDesRear = cp.flightFootForwardRear * blendRate;
    else
        relXDesFront = cp.flightFootForward;
        relXDesRear = cp.flightFootForwardRear;
    end
elseif ctrl.mode == cp.modeLand
    kpSwing = cp.swingKpStance;
    kdSwing = cp.swingKdStance;
    % Preserve the forward foot position achieved in flight, then blend it
    % back to the nominal hip-centered position. A step change here slides
    % the rear wheel backward off the step edge.
    s = min(ctrl.tMode / cp.landFootBlendTime, 1);
    holdScale = 0.5 * (1 + cos(pi * s));
    rearHoldScale = holdScale;
    if cp.useLandRearEdgeHold && isfield(est, 'footEdgeDistance') && any(isfinite(est.footEdgeDistance(3:4)))
        rearEdgeDistance = max(est.footEdgeDistance(3:4));
        clearDistance = -rearEdgeDistance - cp.landRearEdgeClearance;
        clearPhase = min(max(clearDistance / cp.landRearEdgeBlendDistance, 0.0), 1.0);
        edgeHoldScale = 0.5 * (1 + cos(pi * clearPhase));
        rearHoldScale = edgeHoldScale;
    end
    frontHold = (1 - cp.landFootHoldFrontMix) * ctrl.relXLand + ...
        cp.landFootHoldFrontMix * ctrl.relXLandFront;
    rearHold = (1 - cp.landFootHoldRearMix) * ctrl.relXLand + ...
        cp.landFootHoldRearMix * ctrl.relXLandRear;
    relXDesFront = frontHold * holdScale;
    relXDesRear = rearHold * rearHoldScale;
    if isfield(cp, 'useWorldAlignedLandFeet') && cp.useWorldAlignedLandFeet
        alignX = -est.z * tan(est.theta);
        alignX = min(max(alignX, -cp.stanceWorldAlignMax), cp.stanceWorldAlignMax);
        relXDesFront = relXDesFront + alignX;
        relXDesRear = relXDesRear + alignX;
    end
    if isfield(cp, 'landLenRecoverFootGain') && cp.landLenRecoverFootGain > 0.0 && ...
            cp.landLenRecoverStart > 0.0
        if isfield(est, 'legLenPairMin')
            frontLen = est.legLenPairMin(1);
            rearLen = est.legLenPairMin(2);
        else
            frontLen = est.len(1);
            rearLen = est.len(2);
        end
        frontShortage = max(0.0, cp.landLenRecoverStart - frontLen);
        rearShortage = max(0.0, cp.landLenRecoverStart - rearLen);
        relXDesFront = relXDesFront + min(cp.landLenRecoverFootMax, ...
            cp.landLenRecoverFootGain * frontShortage);
        relXDesRear = relXDesRear + min(cp.landLenRecoverFootMax, ...
            cp.landLenRecoverFootGain * rearShortage);
    end
elseif ctrl.mode == cp.modeCrouch || ctrl.mode == cp.modeBoost
    kpSwing = cp.swingKpStance;
    kdSwing = cp.swingKdStance;
    % Keep the feet behind the hips so the leg axis leans forward: the
    % boost then throws the body up AND forward instead of up and back,
    % preserving takeoff speed and removing the nose-up kick. The front and
    % rear offsets are independent because their moment arms about the CoM
    % differ during the final extension.
    relXDesFront = cp.jumpFootBackFront;
    relXDesRear = cp.jumpFootBackRear;
else
    kpSwing = cp.swingKpStance;
    kdSwing = cp.swingKdStance;
    relXDesFront = 0.0;
    relXDesRear = 0.0;
    if ctrl.mode == cp.modeDrive
        if isfield(cp, 'driveFootOffsetFront')
            relXDesFront = cp.driveFootOffsetFront;
        end
        if isfield(cp, 'driveFootOffsetRear')
            relXDesRear = cp.driveFootOffsetRear;
        end
    end
    if cp.useWorldAlignedStanceFeet
        alignX = -est.z * tan(est.theta);
        alignX = min(max(alignX, -cp.stanceWorldAlignMax), cp.stanceWorldAlignMax);
        relXDesFront = relXDesFront + alignX;
        relXDesRear = relXDesRear + alignX;
    end
end

if ~cp.useFlightProfileRate
    relXRateDesFront = 0.0;
    relXRateDesRear = 0.0;
end
tf = kpSwing * (relXDesFront - est.relX(1)) - kdSwing * (est.relVX(1) - relXRateDesFront);
tr = kpSwing * (relXDesRear - est.relX(2)) - kdSwing * (est.relVX(2) - relXRateDesRear);
if ctrl.mode == cp.modeBoost
    omegaForceMax = cp.boostSwingOmegaForceMax;
    frontOmegaForce = min(max(cp.boostFrontSwingOmegaK * est.omega, -omegaForceMax), omegaForceMax);
    rearOmegaForce = min(max(cp.boostRearSwingOmegaK * est.omega, -omegaForceMax), omegaForceMax);
    tf = tf + cp.boostFrontSwingFF + frontOmegaForce;
    tr = tr + cp.boostRearSwingFF + rearOmegaForce;
elseif ctrl.mode == cp.modeFlight
    % Angular-momentum correction is most useful immediately after liftoff.
    % Holding it for the whole flight fights the later foot-forward placement
    % needed for landing, so the 3-D jump can optionally fade it out. The
    % default infinite hold time preserves the planar Stage-3 behavior.
    omegaGainScale = 1.0;
    if ctrl.tMode > cp.flightSwingOmegaHoldTime
        if cp.flightSwingOmegaFadeTime <= 0.0
            omegaGainScale = 0.0;
        else
            sFade = min((ctrl.tMode - cp.flightSwingOmegaHoldTime) / cp.flightSwingOmegaFadeTime, 1.0);
            omegaGainScale = 0.5 * (1 + cos(pi * sFade));
        end
    end
    tf = tf + omegaGainScale * cp.flightFrontSwingOmegaK * est.omega;
    tr = tr + omegaGainScale * cp.flightRearSwingOmegaK * est.omega;
end

if ctrl.mode == cp.modeFault
    tf = 0.0;
    tr = 0.0;
end

u = [pf; pr; tf; tr; fwf; fwr];

info = struct();
info.mode = ctrl.mode;
info.zRef = zRef;
info.vDes = vDes;
info.thetaRef = thetaRef;
info.fwTotal = fwTotal;
info.rDes = rDes;
info.rRateDes = rRateDes;
info.relXDes = [relXDesFront; relXDesRear];
info.relXRateDes = [relXRateDesFront; relXRateDesRear];
info.swingKp = kpSwing;
info.swingKd = kdSwing;
info.faultReason = ctrl.faultReason;
end

function ctrl = enterMode(ctrl, mode)
ctrl.mode = mode;
ctrl.tMode = 0.0;
ctrl.wheelInt = 0.0;
end


function scale = controllerMassScale(est, cp, lightGain, heavyGain)
scale = 1.0;
if ~cp.useMassScaleCompensation
    return;
end
if isfield(est, 'massScale') && isfinite(est.massScale)
    estimatedScale = min(max(est.massScale, 0.80), 1.20);
    delta = estimatedScale - 1.0;
    if delta >= 0.0
        gain = heavyGain;
    else
        gain = lightGain;
    end
    deadband = max(cp.massScaleCompensationDeadband, 0.0);
    if abs(delta) <= deadband
        return;
    end
    deltaEffective = delta - sign(delta) * deadband;
    scale = 1.0 + gain * deltaEffective;
    scale = min(max(scale, 0.80), 1.20);
end
end

function loss = modeledWheelLoss(speed, cp)
loss = cp.wheelCoulombForceTotal * tanh(speed / 0.02) + ...
    cp.wheelViscousForceTotal * speed;
end

function scaleUse = deadbandedWheelLossScale(scale, cp)
scaleUse = 1.0;
delta = scale - 1.0;
deadband = 0.0;
if isfield(cp, 'wheelLossScaleDeadband')
    deadband = max(cp.wheelLossScaleDeadband, 0.0);
end
if abs(delta) > deadband
    outerBand = 2.0 * deadband;
    blend = min(max((abs(delta) - deadband) / max(outerBand - deadband, 1e-9), 0.0), 1.0);
    blend = blend * blend * (3.0 - 2.0 * blend);
    scaleUse = 1.0 + delta * blend;
end
scaleUse = min(max(scaleUse, 0.40), 2.50);
end

function [pf, pr] = stanceLegForces(est, p, cp, zRef, thetaRef, azMin, azMax, fwTotal, pitchKpUse, pitchKdUse)
azDes = cp.heightKp * (zRef - est.z) - cp.heightKd * est.vz;
azDes = min(max(azDes, azMin), azMax);
massScale = controllerMassScale(est, cp, cp.massScaleCompensationGain, cp.massScaleCompensationGainHeavy);
forceTotal = p.mBody * massScale * (p.g + azDes);

% Feedforward the traction pitch moment (force at ground level, arm = body
% height): the leg-force split must bias load forward to absorb it. The
% commanded force overestimates real traction once the wheel motors saturate
% or slip, so the feedforward term is clamped to the physical scale of the
% achievable traction moment.
ffMoment = cp.wheelPitchMomentFF * est.z * fwTotal;
ffMoment = min(max(ffMoment, -cp.wheelPitchFFMax), cp.wheelPitchFFMax);
pitchMassScale = controllerMassScale(est, cp, cp.massScalePitchCompensationGain, cp.massScalePitchCompensationGainHeavy);
pitchMoment = pitchMassScale * (pitchKpUse * (thetaRef - est.theta) - pitchKdUse * est.omega) - ffMoment;
forceBias = pitchMoment / (2 * p.hipX);

if est.bothContacts
    pf = 0.5 * forceTotal + forceBias;
    pr = 0.5 * forceTotal - forceBias;
elseif est.contact(1)
    % Front-only support ahead of the CoM turns the entire vertical force
    % into a nose-up moment; back it off while the nose is already rising
    % so the rear wheel can touch down and share the load.
    poseError = est.theta - thetaRef;
    noseUp = max(0, poseError);
    noseUpRate = max(0, est.omega) * double(poseError > -0.02);
    scale = max(0, 1 - cp.singleFrontKp * noseUp - cp.singleFrontKd * noseUpRate);
    pf = forceTotal * scale;
    pr = 0.0;
elseif est.contact(2)
    noseDown = max(0, thetaRef - est.theta);
    scale = max(0, 1 - cp.singleRearKp * noseDown - cp.singleRearKd * max(0, -est.omega));
    pf = 0.0;
    pr = forceTotal * scale;
else
    pf = 0.5 * forceTotal;
    pr = 0.5 * forceTotal;
end

pf = max(0, pf);
pr = max(0, pr);
end

function [pf, pr] = boostLegForces(est, p, cp, fwTotal)
azCommand = cp.boostKv * (cp.vLiftTarget - est.vz);
azCommand = min(max(azCommand, cp.boostAzMin), cp.boostAzMax);
massScale = controllerMassScale(est, cp, cp.massScaleCompensationGain, cp.massScaleCompensationGainHeavy);
forceTotal = p.mBody * massScale * (p.g + azCommand);

ffMoment = cp.wheelPitchMomentFF * est.z * fwTotal;
ffMoment = min(max(ffMoment, -cp.wheelPitchFFMax), cp.wheelPitchFFMax);
pitchMassScale = controllerMassScale(est, cp, cp.massScalePitchCompensationGain, cp.massScalePitchCompensationGainHeavy);
pitchMoment = pitchMassScale * (cp.boostPitchKp * (cp.boostPitchTarget - est.theta) - cp.boostPitchKd * est.omega) - ffMoment;
forceBias = pitchMoment / (2 * p.hipX);

% Extension-progress synchronization. A positive length difference means the
% front pair is ahead of the rear pair; biasing force away from the leading
% pair keeps the extension end times together instead of letting the last
% grounded pair inject angular momentum alone.
lenDiff = est.len(1) - est.len(2);
lenRateDiff = est.lenRate(1) - est.lenRate(2);
syncBias = cp.boostLenSyncKp * lenDiff + cp.boostLenSyncKd * lenRateDiff;
syncCap = cp.boostSyncMaxFrac * forceTotal;
syncBias = min(max(syncBias, -syncCap), syncCap);

% A rear-only push during boost pitches the body nose-up; keep a minimum
% share on the front leg so the extension stays nearer the CoM, and cap
% the front/rear imbalance so the late-extension push does not kick the
% body into a nose-down rotation carried through the flight.
pf = max(cp.boostMinFrontFrac * forceTotal, 0.5 * forceTotal + forceBias - syncBias);
pr = max(0, 0.5 * forceTotal - forceBias + syncBias);
pr = min(pr, pf + cp.boostMaxImbalance * forceTotal);
pf = min(pf, pr + cp.boostMaxImbalance * forceTotal);
end

function [pf, pr, rDes, rRateDes] = flightLegForces(ctrl, est, p, cp)
t = ctrl.tMode;
lenTargetRate = 0.0;
if t < cp.flightRetractTime
    lenTarget = cp.flightRetractLen;
elseif t < cp.flightExtendEndTime
    extendTime = cp.flightExtendEndTime - cp.flightRetractTime;
    s = (t - cp.flightRetractTime) / extendTime;
    lenDelta = cp.flightLandLen - cp.flightRetractLen;
    lenTarget = cp.flightRetractLen + lenDelta * 0.5 * (1 - cos(pi * s));
    lenTargetRate = lenDelta * 0.5 * pi * sin(pi * s) / extendTime;
else
    lenTarget = cp.flightLandLen;
end
rDes = [lenTarget; lenTarget];
rRateDes = [lenTargetRate; lenTargetRate];

if ~cp.useFlightProfileRate
    lenTargetRate = 0.0;
    rRateDes = [0.0; 0.0];
end
pf = cp.lenKpFlight * (lenTarget - est.len(1)) - ...
    cp.lenKdFlight * (est.lenRate(1) - lenTargetRate);
pr = cp.lenKpFlight * (lenTarget - est.len(2)) - ...
    cp.lenKdFlight * (est.lenRate(2) - lenTargetRate);

% Keep the explicit dependency on parameters visible and bounded in units of
% leg-pair force. The plant applies the final actuator envelope.
pf = min(max(pf, -p.legForceNegativeMax), 0.6 * p.legForceStaticMax);
pr = min(max(pr, -p.legForceNegativeMax), 0.6 * p.legForceStaticMax);
end
