function lock = tachikomaWheelLockParams()
%TACHIKOMAWHEELLOCKPARAMS Parameters for wheel position-lock evaluation.
%   Torque values are output-side values of the Repeat Max 2006 + 27:1 hub
%   drive. Force values are divided by the 0.03 m wheel radius and are in the
%   wheel rolling direction.

skeleton = tachikomaSkeletonParams();
actuator = qddActuatorParams('RepeatMax24-27Hub');
radius = skeleton.geometry.wheelRadius;

lock = struct();
lock.actuator = actuator;
lock.wheelRadius = radius;
lock.continuousTorque = actuator.continuousTorque;
lock.peakTorque = actuator.peakTorque;
lock.coulombFriction = actuator.coulombFriction;
lock.viscousFriction = actuator.viscousFriction;
lock.rollingContinuousForce = actuator.continuousTorque / radius;
lock.rollingPeakForce = actuator.peakTorque / radius;
lock.rollingContinuousForceWithFriction = ...
    (actuator.continuousTorque + actuator.coulombFriction) / radius;
lock.rollingPeakForceWithFriction = ...
    (actuator.peakTorque + actuator.coulombFriction) / radius;

% Position-hold controller used by the feasibility model. The proportional
% gain alone keeps the continuous-torque error below the Stage-6 drift target;
% the small integral term removes long-term bias without relying on brake
% hardware. These gains are evaluation parameters, not yet production walking
% controller gains.
lock.positionKp = 2.0;       % N m/rad, output side
lock.velocityKd = 0.05;      % N m s/rad, output side
lock.integralKi = 6.0;       % N m/(rad s), output side
lock.integralTorqueLimit = 0.12; % N m, output-side integral contribution limit
lock.omegaStaticEpsilon = 0.02; % rad/s, same smoothing scale as actuator loss

% First-pass electrical/thermal model. The 2100 KV motor constant follows
% from the published no-load speed and 27:1 gearbox. Winding resistance is
% not published; use a sensitivity range around a 50 mohm estimate instead
% of presenting the result as a hardware certification.
motorKvRpmPerVolt = 2100.0;
motorKv = motorKvRpmPerVolt * 2.0 * pi / 60.0; % rad/s/V
lock.motorKv = motorKv;
lock.motorKt = 1.0 / motorKv; % N m/A at rotor before gearbox
lock.windingResistanceEstimate = 0.05;
lock.windingResistanceRange = [0.03, 0.08];
lock.thermalNote = "Resistance and thermal impedance are sensitivity assumptions; continuous torque remains the authoritative thermal limit.";
end
