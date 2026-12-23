function ctrl = initWalkingForceController(options)
%INITWALKINGFORCECONTROLLER State of the walking stance/swing force layer.
%   This is the fast execution layer of issue #51: a stance force-allocation
%   QP tracking a PD body wrench, and Bezier swing control with joint PD and
%   gravity feedforward, emitting MIT-format per-joint commands. It is designed
%   for the 500 Hz force-allocation rate of issue #43 but accepts any tick.

arguments
    options.skeleton struct = tachikomaSkeletonParams()
    options.mass (1, 1) double = NaN
    options.mu (1, 1) double = 0.7
    options.maxNormalForce (1, 1) double = 180.0
    options.maxRollingForce (1, 1) double = 20.0
    options.positionKp (3, 1) double = [900.0; 900.0; 1600.0]
    options.positionKd (3, 1) double = [40.0; 40.0; 70.0]
    options.attitudeKp (1, 1) double = 120.0
    options.attitudeKd (1, 1) double = 12.0
    options.attitudeKi (1, 1) double = 15.0
    options.attitudeKiMomentLimit (1, 1) double = 2.5
    options.swingKp (1, 1) double = 60.0
    options.swingKd (1, 1) double = 3.0
    options.swingKpJoint (3, 1) double = [25.0; 35.0; 35.0]
    options.swingKdJoint (3, 1) double = [1.5; 2.0; 2.0]
    options.stanceKpJoint (3, 1) double = [0.0; 0.0; 0.0]
    options.stanceKdJoint (3, 1) double = [1.0; 1.5; 1.5]
    options.stepHeightClearance (1, 1) double = 0.04
    options.lateContactDescentRate (1, 1) double = 0.08
end

skeleton = options.skeleton;
ctrl = struct();
ctrl.skeleton = skeleton;
if isnan(options.mass)
    ctrl.mass = skeleton.massBudget.fullMassTarget;
else
    ctrl.mass = options.mass;
end
ctrl.mu = options.mu;
ctrl.maxNormalForce = options.maxNormalForce;
ctrl.maxRollingForce = options.maxRollingForce;
ctrl.positionKp = options.positionKp(:);
ctrl.positionKd = options.positionKd(:);
ctrl.attitudeKp = options.attitudeKp;
ctrl.attitudeKd = options.attitudeKd;
ctrl.attitudeKi = options.attitudeKi;
ctrl.attitudeKiMomentLimit = options.attitudeKiMomentLimit;
ctrl.attitudeIntError = zeros(3, 1);
ctrl.swingKp = options.swingKp;
ctrl.swingKd = options.swingKd;
ctrl.swingKpJoint = options.swingKpJoint(:);
ctrl.swingKdJoint = options.swingKdJoint(:);
ctrl.stanceKpJoint = options.stanceKpJoint(:);
ctrl.stanceKdJoint = options.stanceKdJoint(:);
ctrl.stepHeightClearance = options.stepHeightClearance;
ctrl.lateContactDescentRate = options.lateContactDescentRate;

ctrl.activeSet = [];
ctrl.earlyContactEvents = zeros(0, 2);
ctrl.lateContactEvents = zeros(0, 2);
ctrl.probeDepth = zeros(4, 1);
ctrl.swingContactLatch = false(4, 1);
end
