function values = tachikomaScenarioDefaults()
%TACHIKOMASCENARIODEFAULTS Default workspace values for scenario-parameterized models.
%   The generated Simulink models reference these variables for terrain,
%   contact, actuator, disturbance, measurement, and controller scenario
%   parameters. SimulationInput.setVariable overrides them per run during
%   parsim campaigns. This function assigns only missing base-workspace
%   variables, so explicit caller settings are preserved.

contact = tachikomaContactParams();
stepX = 3.0;
stepHeight = 0.40;
slopeAngleDeg = 0.0;
terrain = tachikomaTerrainGeometry(stepX, stepHeight, slopeAngleDeg);

values = struct();
values.tachikomaStepX = stepX;
values.tachikomaStepHeight = stepHeight;
values.tachikomaSlopeAngleDeg = slopeAngleDeg;
values.tachikomaFloorRotation = terrain.floorRotation;
values.tachikomaFloorTranslation = terrain.floorTranslation;
values.tachikomaFloorDimensions = terrain.floorDimensions;
values.tachikomaStepTranslation = terrain.stepTranslation;
values.tachikomaStepDimensions = terrain.stepDimensions;
values.tachikomaContactMuStatic = contact.muStatic;
values.tachikomaContactMuDynamic = contact.muDynamic;
values.tachikomaMassScale = 1.0;
values.tachikomaComOffsetSim = [0.0, 0.0, 0.0];
values.tachikomaInitialBodyPositionSim = [0.0, 0.34, 0.0];
values.tachikomaInitialBodyVelocitySim = [0.0, 0.0, 0.0];
values.tachikomaInitialBodyRotationSim = eye(3);
values.tachikomaActuatorFrictionScale = 1.0;
values.tachikomaWheelActuatorFrictionScale = 1.0;
values.tachikomaLegActuatorVariant = 1.0;
values.tachikomaWheelActuatorVariant = 4.0;
values.tachikomaBodyDisturbanceParams = zeros(12, 1);
values.tachikomaScenarioMeasurementVector = zeros(8, 1);
values.tachikomaScenarioControllerVector = zeros(117, 1);
if exist('tachikomaWalkingScenarioVector', 'file') == 2
    values.tachikomaWalkingScenarioVec = tachikomaWalkingScenarioVector(struct());
else
    values.tachikomaWalkingScenarioVec = zeros(48, 1);
end

names = fieldnames(values);
for k = 1:numel(names)
    name = names{k};
    if evalin('base', sprintf('exist(''%s'', ''var'')', name)) == 0
        assignin('base', name, values.(name));
    else
        values.(name) = evalin('base', name);
    end
end
end
