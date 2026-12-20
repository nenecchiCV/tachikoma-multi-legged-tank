function mit = tachikomaTorqueCommandToMitBus(torqueCmd, jointPosition, jointVelocity, wheelSpeed, options)
%TACHIKOMATORQUECOMMANDTOMITBUS Express pure torque output in MIT-mode form.
%   The legacy jump controller produces pure J^T force torques. Encoding them
%   as tau_ff with zero PD gains makes the conversion exact while putting the
%   signal on the same MIT-mode lower interface used by model-based and RL
%   controllers. Nonzero position/velocity gains can be introduced later
%   without changing the bus semantics.

if nargin < 2 || isempty(jointPosition)
    jointPosition = zeros(4, 3);
end
if nargin < 3 || isempty(jointVelocity)
    jointVelocity = zeros(4, 3);
end
if nargin < 4 || isempty(wheelSpeed)
    wheelSpeed = zeros(4, 1);
end
if nargin < 5 || isempty(options)
    options = struct();
end
kp = optionValue(options, 'kp', zeros(4, 3));
kd = optionValue(options, 'kd', zeros(4, 3));
wheelSpeedKp = optionValue(options, 'wheelSpeedKp', zeros(4, 1));
wheelSpeedCmd = optionValue(options, 'wheelSpeedCmd', wheelSpeed);

mit = struct();
mit.qDes = jointPosition;
mit.qdDes = jointVelocity;
mit.kp = kp;
mit.kd = kd;
mit.tauFF = [torqueCmd.hipRollTorqueCmd(:), ...
    torqueCmd.hipPitchTorqueCmd(:), torqueCmd.kneeTorqueCmd(:)];
mit.wheelSpeedCmd = wheelSpeedCmd(:);
mit.wheelSpeedKp = wheelSpeedKp(:);
mit.wheelTorqueFF = torqueCmd.wheelTorqueCmd(:);
mit.encoding = "pure torque as tauFF with zero PD gains";
end

function value = optionValue(options, name, defaultValue)
if isfield(options, name) && ~isempty(options.(name))
    value = options.(name);
else
    value = defaultValue;
end
end
