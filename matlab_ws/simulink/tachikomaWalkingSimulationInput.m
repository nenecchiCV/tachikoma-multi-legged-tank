function simIn = tachikomaWalkingSimulationInput(seed, tEnd, scenario, modelName)
%TACHIKOMAWALKINGSIMULATIONINPUT Build a SimulationInput for one walking case.
%   Same explicit-variable contract as tachikomaSimulationInput, extended
%   with the walking scenario vector of tachikomaWalkingScenarioVector. The
%   walking gates run on flat ground, so the terrain step is placed far
%   outside the motion range unless the scenario says otherwise.

if nargin < 1 || isempty(seed), seed = 1; end
if nargin < 2 || isempty(tEnd), tEnd = 10.0; end
if nargin < 3 || isempty(scenario), scenario = struct(); end
if nargin < 4 || isempty(modelName), modelName = 'tachikoma_walking_closed_loop'; end

if ~isfield(scenario, 'stepX') || isempty(scenario.stepX)
    scenario.stepX = 50.0;
end
vars = tachikomaScenarioVariables(scenario, seed);
vars.tachikomaWalkingScenarioVec = tachikomaWalkingScenarioVector(scenario);

simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setModelParameter('StopTime', num2str(tEnd, 15));
names = fieldnames(vars);
for k = 1:numel(names)
    simIn = simIn.setVariable(names{k}, vars.(names{k}));
end
end
