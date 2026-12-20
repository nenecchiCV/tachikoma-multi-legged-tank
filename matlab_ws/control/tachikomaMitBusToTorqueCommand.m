function torqueCmd = tachikomaMitBusToTorqueCommand(mit, jointPosition, jointVelocity, wheelSpeed)
%TACHIKOMAMITBUSTOTORQUECOMMAND Evaluate MIT-mode commands as actuator torque.
%   This is the torque-generation boundary used by the present Simscape
%   plant. It is intentionally small and explicit: joint torque is the sum of
%   position PD, velocity PD, and feedforward torque; wheel torque is speed
%   feedback plus feedforward. With zero gains and measured q/qd references,
%   the legacy pure-torque path is bit-exact except for floating-point order.

if nargin < 4 || isempty(wheelSpeed)
    wheelSpeed = zeros(4, 1);
end
jointTau = mit.kp .* (mit.qDes - jointPosition) + ...
    mit.kd .* (mit.qdDes - jointVelocity) + mit.tauFF;
wheelTau = mit.wheelSpeedKp .* (mit.wheelSpeedCmd - wheelSpeed) + mit.wheelTorqueFF;

torqueCmd = struct();
torqueCmd.hipRollTorqueCmd = jointTau(:, 1);
torqueCmd.hipPitchTorqueCmd = jointTau(:, 2);
torqueCmd.kneeTorqueCmd = jointTau(:, 3);
torqueCmd.wheelTorqueCmd = wheelTau(:);
end
