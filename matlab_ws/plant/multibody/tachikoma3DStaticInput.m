function inputData = tachikoma3DStaticInput(modelName, tEnd)
%TACHIKOMA3DSTATICINPUT Statically consistent torque input for nominal stance.
%   Each physical leg carries one quarter of frame weight. The force-to-torque
%   conversion uses the same ideal absolute-knee coordinate as the controller.

if nargin < 2 || isempty(tEnd)
    tEnd = 0.2;
end
skeleton = tachikomaSkeletonParams();
q = nominalJointPositions3D(skeleton);
% The contact carries the leg-segment weight directly once gravity
% compensation holds the segments. The extension force therefore carries the
% hip-borne assembly share only: torso assembly plus the four hip clusters.
massHipBorne = skeleton.bodyMasses.torsoAssembly + 4 * skeleton.legMasses.hipCluster;
pLeg = 0.25 * massHipBorne * 9.80665;
cmd = legCommandToJointTorque3D(repmat(pLeg, 4, 1), zeros(4, 1), zeros(4, 1), ...
    zeros(4, 1), q, zeros(3, 1), skeleton.geometry.thighLength, skeleton.geometry.wheelRadius);
tauGrav = legGravityTorque3D(q, skeleton.legMasses, skeleton.geometry.thighLength, 9.80665);
values = struct();
values.hipRollTorqueCmd = tauGrav(:, 1).';
values.hipPitchTorqueCmd = cmd.hipPitchTorque.' + tauGrav(:, 2).';
values.kneeTorqueCmd = cmd.kneeTorque.' + tauGrav(:, 3).';
values.wheelTorqueCmd = zeros(1, 4);

inputData = createInputDataset(modelName, 'UpdateDiagram', true);
time = [0, tEnd];
names = fieldnames(values);
for k = 1:numel(names)
    data = values.(names{k});
    inputData{1}.(names{k}) = timeseries(repmat(data(:), [1, 1, numel(time)]), time);
end
end
