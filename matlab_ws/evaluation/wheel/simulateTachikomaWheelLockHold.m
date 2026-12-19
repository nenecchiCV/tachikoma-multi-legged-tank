function result = simulateTachikomaWheelLockHold(rollingForce, options)
%SIMULATETACHIKOMAWHEELLOCKHOLD Simulate one position-locked wheel.
%   ROLLINGFORCE is the tangential rolling-direction ground force in newtons.
%   A positive sign accelerates positive wheel rotation; the sign does not
%   affect the feasibility metrics. The model includes output-side actuator
%   lag, torque-speed saturation, PI/PD position holding, and static/kinetic
%   gearbox friction. It is an independent-wheel boundary model: full-body
%   force allocation determines ROLLINGFORCE, while this model evaluates the
%   resulting wheel-angle drift.

arguments
    rollingForce (1, 1) double
    options.duration (1, 1) double = 0.80
    options.dt (1, 1) double = 0.0005
    options.disturbanceStart (1, 1) double = 0.05
    options.disturbanceRamp (1, 1) double = 0.02
    options.lock struct = tachikomaWheelLockParams()
end

lock = options.lock;
p = lock.actuator;
dt = options.dt;
time = (0.0:dt:options.duration).';
n = numel(time);
theta = zeros(n, 1);
omega = zeros(n, 1);
tauState = zeros(n, 1);
tauCommand = zeros(n, 1);
tauFriction = zeros(n, 1);
forceProfile = zeros(n, 1);
integralError = 0.0;
thetaNow = 0.0;
omegaNow = 0.0;
tauNow = 0.0;
distTorque = rollingForce * lock.wheelRadius;
for k = 1:n
    t = time(k);
    if t < options.disturbanceStart
        scale = 0.0;
    else
        scale = min(1.0, (t - options.disturbanceStart) / max(options.disturbanceRamp, dt));
    end
    torqueDistNow = scale * distTorque;
    forceProfile(k) = scale * rollingForce;

    positionError = -thetaNow;
    integralTorque = lock.integralKi * integralError;
    integralTorque = min(max(integralTorque, -lock.integralTorqueLimit), lock.integralTorqueLimit);
    cmdUnsat = lock.positionKp * positionError - lock.velocityKd * omegaNow + integralTorque;
    torqueLimit = qddTorqueEnvelope(p, omegaNow);
    cmd = min(max(cmdUnsat, -torqueLimit), torqueLimit);
    if abs(cmdUnsat) <= torqueLimit + 1e-12 || cmdUnsat * positionError < 0.0
        integralError = integralError + positionError * dt;
        integralTorqueNext = lock.integralKi * integralError;
        if abs(integralTorqueNext) > lock.integralTorqueLimit
            integralError = sign(integralTorqueNext) * lock.integralTorqueLimit / lock.integralKi;
        end
    end

    tauNow = tauNow + (cmd - tauNow) * dt / (p.responseTime + dt);
    friction = -p.coulombFriction * tanh(omegaNow / lock.omegaStaticEpsilon) - ...
        p.viscousFriction * omegaNow;
    alpha = (torqueDistNow + tauNow + friction) / p.rotorInertiaOutput;
    omegaNow = omegaNow + alpha * dt;
    thetaNow = thetaNow + omegaNow * dt;

    theta(k) = thetaNow;
    omega(k) = omegaNow;
    tauState(k) = tauNow;
    tauCommand(k) = cmd;
    tauFriction(k) = friction;
end

drift = lock.wheelRadius * theta;
steadyMask = time >= time(end) - 0.10;
steadyTorque = mean(abs(tauState(steadyMask)));
rmsTorque = sqrt(mean(tauState(steadyMask).^2));
current = outputTorqueToPhaseCurrent(abs(tauState), lock);
copperPowerEstimate = current.^2 * lock.windingResistanceEstimate;

result = struct();
result.time = time;
result.theta = theta;
result.omega = omega;
result.tauState = tauState;
result.tauCommand = tauCommand;
result.tauFriction = tauFriction;
result.forceProfile = forceProfile;
result.drift = drift;
result.maxAbsTheta = max(abs(theta));
result.maxAbsDrift = max(abs(drift));
result.finalAbsDrift = abs(drift(end));
result.maxAbsOmega = max(abs(omega));
result.steadyTorque = steadyTorque;
result.rmsTorque = rmsTorque;
result.maxAbsTorque = max(abs(tauState));
result.continuousTorquePass = steadyTorque <= lock.continuousTorque + 1e-12;
result.steadyCurrentEstimate = interp1(time, current, time(end), 'previous');
result.steadyCopperPowerEstimate = interp1(time, copperPowerEstimate, time(end), 'previous');
result.steadyCopperPowerRange = result.steadyCurrentEstimate^2 * lock.windingResistanceRange;
result.lock = lock;
result.rollingForce = rollingForce;
result.disturbanceTorque = distTorque;
end

function current = outputTorqueToPhaseCurrent(torque, lock)
current = torque / max(lock.actuator.gearRatio * lock.actuator.efficiency * lock.motorKt, eps);
end
