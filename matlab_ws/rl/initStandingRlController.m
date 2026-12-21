function ctrl = initStandingRlController(options)
%INITSTANDINGRLCONTROLLER State of the sim-to-sim standing policy controller.
%   The controller evaluates the exported Isaac Lab MLP policy at the 50 Hz
%   control rate of the training environment (sim.dt 5 ms x decimation 4)
%   and re-evaluates the MIT-mode torque at the 200 Hz physics rate. All
%   observation inputs are estimator-interface signals: the walking
%   estimator output, IMU gyro, and encoder readings. Plant truth never
%   enters. The MIT conversion follows the actuator contract of the Isaac
%   task: leg stiffness 8.0, leg damping 0.35, wheel position stiffness
%   0.08, wheel velocity damping 0.015.

arguments
    options.controlDt (1, 1) double = 0.02
    options.torqueDt (1, 1) double = 0.005
    options.actionScale (1, 1) double = 0.15
    options.legStiffness (1, 1) double = 8.0
    options.legDamping (1, 1) double = 0.35
    options.wheelPositionStiffness (1, 1) double = 0.08
    options.wheelDamping (1, 1) double = 0.015
    options.defaultJointPosition (4, 3) double = nominalJointPositions3D()
    options.policy struct = struct()
end

ctrl = struct();
ctrl.time = 0.0;
ctrl.nextUpdateTime = 0.0;
ctrl.controlDt = options.controlDt;
ctrl.torqueDt = options.torqueDt;
ctrl.actionScale = options.actionScale;
ctrl.legStiffness = options.legStiffness;
ctrl.legDamping = options.legDamping;
ctrl.wheelPositionStiffness = options.wheelPositionStiffness;
ctrl.wheelDamping = options.wheelDamping;
ctrl.defaultJointPosition = options.defaultJointPosition;

qNomFlatMatlab = reshape(options.defaultJointPosition.', 12, 1);
P = jointOrderingIsaacLab('matlabToIsaac');
ctrl.defaultIsaacLogical = P * qNomFlatMatlab;

ctrl.lastAction = zeros(12, 1);
ctrl.prevCommandMatlab = qNomFlatMatlab;
ctrl.lastTorque16 = zeros(16, 1);
ctrl.wheelAngleInt = zeros(4, 1);
ctrl.numUpdates = 0.0;
ctrl.estopActive = false;

if isempty(fieldnames(options.policy))
    ctrl.policy = loadStandingPolicyMLP();
else
    ctrl.policy = options.policy;
end
end
