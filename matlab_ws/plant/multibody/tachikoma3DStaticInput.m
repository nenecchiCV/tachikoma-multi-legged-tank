function inputData = tachikoma3DStaticInput(modelName, tEnd)
%TACHIKOMA3DSTATICINPUT Statically consistent torque input for nominal stance.
%   Each physical leg carries one quarter of frame weight. The force-to-torque
%   conversion uses the same ideal absolute-knee coordinate as the controller.

if nargin < 2 || isempty(tEnd)
    tEnd = 0.2;
end
skeleton = tachikomaSkeletonParams();
% Each stance foot carries one quarter of the whole frame weight (hip-borne
% assembly plus the leg segments). The segment-weight holding torque is added
% on top of the force Jacobian term: tau = J.'*F + dU/dq.
staticTorque = tachikoma3DStaticTorqueCommand(skeleton);
values = struct();
values.hipRollTorqueCmd = staticTorque.hipRoll.';
values.hipPitchTorqueCmd = staticTorque.hipPitch.';
values.kneeTorqueCmd = staticTorque.knee.';
values.wheelTorqueCmd = staticTorque.wheel.';

inputData = createInputDataset(modelName, 'UpdateDiagram', true);
time = [0, tEnd];
names = fieldnames(values);
for k = 1:numel(names)
    data = values.(names{k});
    inputData{1}.(names{k}) = timeseries(repmat(data(:), [1, 1, numel(time)]), time);
end
end
