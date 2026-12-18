function vars = tachikomaScenarioVariables(scenario, seed)
%TACHIKOMASCENARIOVARIABLES Resolve one Stage-6 scenario to model variables.
%   SCENARIO is a struct with optional fields:
%     stepX, stepHeight, slopeAngleDeg
%     contactFrictionCoefficient, contactMuScale, contactMuStatic,
%       contactMuDynamic
%     massScale, comOffsetRobot, comOffsetSim
%     actuatorFrictionScale, wheelActuatorFrictionScale
%     legActuatorVariant, wheelActuatorVariant
%     bodyDisturbanceParams or disturbance
%     measurementVector or noiseSeed
%     controllerVector or controllerOverride
%   CoM/vector inputs ending in ROBOT use x-forward/y-left/z-up coordinates;
%   simulation variables use x-forward/y-up/z-right. Missing values use the
%   production defaults. The measurement vector always carries SEED so noise
%   realizations are reproducible in serial, parfeval, and parsim execution.

if nargin < 1 || isempty(scenario)
    scenario = struct();
end
if nargin < 2 || isempty(seed)
    seed = 1;
end

contact = tachikomaContactParams();
stepX = scenarioValue(scenario, 'stepX', 3.0);
stepHeight = scenarioValue(scenario, 'stepHeight', 0.40);
slopeAngleDeg = scenarioValue(scenario, 'slopeAngleDeg', 0.0);
terrain = tachikomaTerrainGeometry(stepX, stepHeight, slopeAngleDeg);

muStatic = contact.muStatic;
muDynamic = contact.muDynamic;
if isfield(scenario, 'contactFrictionCoefficient') && ~isempty(scenario.contactFrictionCoefficient)
    muScale = scenario.contactFrictionCoefficient / contact.muDynamic;
    muStatic = contact.muStatic * muScale;
    muDynamic = scenario.contactFrictionCoefficient;
end
if isfield(scenario, 'contactMuScale') && ~isempty(scenario.contactMuScale)
    muStatic = muStatic * scenario.contactMuScale;
    muDynamic = muDynamic * scenario.contactMuScale;
end
muStatic = scenarioValue(scenario, 'contactMuStatic', muStatic);
muDynamic = scenarioValue(scenario, 'contactMuDynamic', muDynamic);

comOffsetSim = [0.0, 0.0, 0.0];
if isfield(scenario, 'comOffsetRobot') && ~isempty(scenario.comOffsetRobot)
    r = scenario.comOffsetRobot(:).';
    comOffsetSim = [r(1), r(3), -r(2)];
end
comOffsetSim = scenarioValue(scenario, 'comOffsetSim', comOffsetSim);

skeletonGeometry = tachikomaSkeletonParams().geometry;
initialEulerRobotDeg = [0.0, 0.0, 0.0];
if isfield(scenario, 'initialEulerRobotDeg') && ~isempty(scenario.initialEulerRobotDeg)
    initialEulerRobotDeg = scenario.initialEulerRobotDeg(:).';
end
if isfield(scenario, 'initialRollDeg') && ~isempty(scenario.initialRollDeg)
    initialEulerRobotDeg(1) = scenario.initialRollDeg;
end
if isfield(scenario, 'initialPitchDeg') && ~isempty(scenario.initialPitchDeg)
    initialEulerRobotDeg(2) = scenario.initialPitchDeg;
end
if isfield(scenario, 'initialYawDeg') && ~isempty(scenario.initialYawDeg)
    initialEulerRobotDeg(3) = scenario.initialYawDeg;
end
initialHeightOffset = scenarioValue(scenario, 'initialHeightOffset', ...
    skeletonGeometry.hipY * abs(sind(initialEulerRobotDeg(1))));
initialPositionRobot = [0.0, 0.0, ...
    skeletonGeometry.legRadialNominal + skeletonGeometry.wheelRadius + initialHeightOffset];
if isfield(scenario, 'initialPositionRobot') && ~isempty(scenario.initialPositionRobot)
    initialPositionRobot = scenario.initialPositionRobot(:).';
end
initialVelocityRobot = [0.0, 0.0, 0.0];
if isfield(scenario, 'initialVelocityRobot') && ~isempty(scenario.initialVelocityRobot)
    initialVelocityRobot = scenario.initialVelocityRobot(:).';
end
robotToSim = [1, 0, 0; 0, 0, -1; 0, 1, 0];
initialRotationRobot = eulerToRotationMatrix3D(deg2rad(initialEulerRobotDeg(:)));
initialRotationSim = robotToSim.' * initialRotationRobot * robotToSim;
initialPositionSim = [initialPositionRobot(1), initialPositionRobot(3), -initialPositionRobot(2)];
initialVelocitySim = [initialVelocityRobot(1), initialVelocityRobot(3), -initialVelocityRobot(2)];

disturbanceParams = zeros(12, 1);
if isfield(scenario, 'disturbance') && ~isempty(scenario.disturbance)
    disturbanceParams = packBodyDisturbance(scenario.disturbance);
end
disturbanceParams = scenarioValue(scenario, 'bodyDisturbanceParams', disturbanceParams);

cp = tachikomaController4LegParams('multibody');
if isfield(scenario, 'controllerVector') && ~isempty(scenario.controllerVector)
    controllerVector = scenario.controllerVector(:);
else
    controllerVector = packScenarioControllerVector(cp, scenario);
end

measurementVector = zeros(8, 1);
measurementVector(1) = 1.0;
measurementVector(2) = stepX;
measurementVector(3) = stepHeight;
measurementVector(4) = round(seed);
if isfield(scenario, 'noiseSeed') && ~isempty(scenario.noiseSeed)
    measurementVector(4) = round(scenario.noiseSeed);
end
if isfield(scenario, 'measurementVector') && ~isempty(scenario.measurementVector)
    measurementVector = scenario.measurementVector(:);
end

vars = struct();
vars.tachikomaStepX = stepX;
vars.tachikomaStepHeight = stepHeight;
vars.tachikomaSlopeAngleDeg = slopeAngleDeg;
vars.tachikomaFloorRotation = terrain.floorRotation;
vars.tachikomaFloorTranslation = terrain.floorTranslation;
vars.tachikomaFloorDimensions = terrain.floorDimensions;
vars.tachikomaStepTranslation = terrain.stepTranslation;
vars.tachikomaStepDimensions = terrain.stepDimensions;
vars.tachikomaContactMuStatic = muStatic;
vars.tachikomaContactMuDynamic = muDynamic;
vars.tachikomaMassScale = scenarioValue(scenario, 'massScale', 1.0);
vars.tachikomaComOffsetSim = comOffsetSim;
vars.tachikomaInitialBodyPositionSim = initialPositionSim;
vars.tachikomaInitialBodyVelocitySim = initialVelocitySim;
vars.tachikomaInitialBodyRotationSim = initialRotationSim;
vars.tachikomaActuatorFrictionScale = scenarioValue(scenario, 'actuatorFrictionScale', 1.0);
vars.tachikomaWheelActuatorFrictionScale = scenarioValue(scenario, 'wheelActuatorFrictionScale', 1.0);
vars.tachikomaLegActuatorVariant = actuatorVariantNumber(scenarioValue(scenario, 'legActuatorVariant', 1.0), 'leg');
vars.tachikomaWheelActuatorVariant = actuatorVariantNumber(scenarioValue(scenario, 'wheelActuatorVariant', 4.0), 'wheel');
vars.tachikomaBodyDisturbanceParams = disturbanceParams;
vars.tachikomaScenarioMeasurementVector = measurementVector;
vars.tachikomaScenarioControllerVector = controllerVector;
end

function value = scenarioValue(scenario, name, defaultValue)
if isfield(scenario, name) && ~isempty(scenario.(name))
    value = scenario.(name);
else
    value = defaultValue;
end
end

function n = actuatorVariantNumber(value, kind)
if isnumeric(value)
    n = double(value);
    return;
end
key = upper(strrep(strrep(char(string(value)), '-', ''), '_', ''));
if strcmp(kind, 'leg')
    if any(strcmp(key, {'A4', 'GIM81088', 'GIM8108'}))
        n = 1.0;
    elseif any(strcmp(key, {'A2', 'GIM60108', 'GIM6010'}))
        n = 2.0;
    else
        error('tachikomaScenarioVariables:unknownLegActuator', 'Unknown leg actuator variant %s.', char(string(value)));
    end
else
    if any(strcmp(key, {'GM35062HUB', 'GM3506HUB'}))
        n = 3.0;
    elseif any(strcmp(key, {'REPEATMAX2427HUB', 'REPEATMAX24HUB', 'BLDC2427HUB'}))
        n = 4.0;
    else
        error('tachikomaScenarioVariables:unknownWheelActuator', 'Unknown wheel actuator variant %s.', char(string(value)));
    end
end
end

function v = packBodyDisturbance(d)
%PACKBODYDISTURBANCE Pack a disturbance struct into the 12-element plant vector.
%   Fields are forceStart, forceEnd, forceRobot or forceSim, torqueStart,
%   torqueEnd, torqueRobot or torqueSim, and pulseShape.
v = zeros(12, 1);
v(1) = 1.0;
v(2) = disturbanceValue(d, 'forceStart', 0.0);
v(3) = disturbanceValue(d, 'forceEnd', 0.0);
forceSim = [0.0; 0.0; 0.0];
if isfield(d, 'forceRobot') && ~isempty(d.forceRobot)
    r = d.forceRobot(:);
    forceSim = [r(1); r(3); -r(2)];
end
if isfield(d, 'forceSim') && ~isempty(d.forceSim)
    forceSim = d.forceSim(:);
end
v(4:6) = forceSim(1:3);
v(7) = disturbanceValue(d, 'torqueStart', 0.0);
v(8) = disturbanceValue(d, 'torqueEnd', 0.0);
torqueSim = [0.0; 0.0; 0.0];
if isfield(d, 'torqueRobot') && ~isempty(d.torqueRobot)
    r = d.torqueRobot(:);
    torqueSim = [r(1); r(3); -r(2)];
end
if isfield(d, 'torqueSim') && ~isempty(d.torqueSim)
    torqueSim = d.torqueSim(:);
end
v(9:11) = torqueSim(1:3);
v(12) = disturbanceValue(d, 'pulseShape', 1.0);
end

function value = disturbanceValue(d, name, defaultValue)
if isfield(d, name) && ~isempty(d.(name))
    value = d.(name);
else
    value = defaultValue;
end
end
