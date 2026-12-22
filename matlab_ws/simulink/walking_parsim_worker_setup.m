function walking_parsim_worker_setup()
%WALKING_PARSIM_WORKER_SETUP Prepare one parsim worker for walking scenarios.

rootDir = resolve_tachikoma_matlab_ws();
for rel = {'plant','plant/actuator','plant/contact','plant/multibody','estimation','estimation/walking', ...
        'control','control/mode','control/walking','control/qp','evaluation','simulink','simulink/multibody'}
    addpath(fullfile(rootDir, rel{1}));
end
defineTachikomaBuses();
tachikomaScenarioDefaults();
modelName = 'tachikoma_walking_closed_loop';
plantName = 'tachikoma_3d_mb_plant';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if bdIsLoaded(plantName)
    close_system(plantName, 0);
end
modelPath = fullfile(rootDir, 'simulink', [modelName '.slx']);
if isfile(modelPath)
    load_system(modelPath);
end
end
