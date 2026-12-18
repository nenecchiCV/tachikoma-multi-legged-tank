function simIn = tachikomaSimulationInput(seed, tEnd, scenario, modelName)
%TACHIKOMASIMULATIONINPUT Build a SimulationInput for one 3-D scenario.
%   The input carries every terrain/contact/mass/actuator/disturbance/
%   measurement/controller variable explicitly, so parsim workers do not
%   depend on mutable base-workspace state.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 6.0; end
if nargin < 3 || isempty(scenario), scenario = struct(); end
if nargin < 4 || isempty(modelName), modelName = 'tachikoma_3d_mb_closed_loop'; end

vars = tachikomaScenarioVariables(scenario, seed);
simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setModelParameter('StopTime', num2str(tEnd, 15));
names = fieldnames(vars);
for k = 1:numel(names)
    simIn = simIn.setVariable(names{k}, vars.(names{k}));
end
end
