function inputData = planarMultibodyStaticInput(modelName, tEnd)
%PLANARMULTIBODYSTATICINPUT Statically consistent torque input for the nominal posture.
%   The command uses legCommandToJointTorque for half-weight support per pair
%   and duplicates the resulting per-leg torque into left/right bus elements.

if nargin < 2 || isempty(tEnd)
    tEnd = 0.2;
end
skeleton = tachikomaSkeletonParams();
alpha = acos(skeleton.geometry.legRadialNominal / (2 * skeleton.geometry.thighLength));
pPair = 0.5 * skeleton.massFrame * 9.80665;
front = legCommandToJointTorque(pPair, 0, 0, [alpha, -alpha], ...
    skeleton.geometry.thighLength, skeleton.geometry.wheelRadius, 2, 0.0, "world");
rear = legCommandToJointTorque(pPair, 0, 0, [-alpha, alpha], ...
    skeleton.geometry.thighLength, skeleton.geometry.wheelRadius, 2, 0.0, "world");
values = struct();
values.hipRollTorqueCmd = zeros(1, 4);
values.hipPitchTorqueCmd = [front.hipPitchTorque(1), front.hipPitchTorque(1), ...
    rear.hipPitchTorque(1), rear.hipPitchTorque(1)];
values.kneeTorqueCmd = [front.kneeTorque(1), front.kneeTorque(1), ...
    rear.kneeTorque(1), rear.kneeTorque(1)];
values.wheelTorqueCmd = zeros(1, 4);

inputData = createInputDataset(modelName, 'UpdateDiagram', true);
time = [0, tEnd];
names = fieldnames(values);
for k = 1:numel(names)
    data = values.(names{k});
    inputData{1}.(names{k}) = timeseries(repmat(data(:), [1, 1, numel(time)]), time);
end
end
