function tests = test_step_jump_scenario
%TEST_STEP_JUMP_SCENARIO Regression tests for the sensor-only step jump.
tests = functiontests(localfunctions);
end

function testScenarioSuccess(testCase)
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
addpath(fullfile(rootDir, 'estimation'));
addpath(fullfile(rootDir, 'control'));
addpath(fullfile(rootDir, 'evaluation'));
addpath(fullfile(rootDir, 'scenarios'));

result = run_step_jump_scenario(1, 6.0, false, false);
ev = result.evaluation;

verifyTrue(testCase, ev.success, ...
    sprintf('success=false, clearance=%.3f, wall=%.1f', ev.clearanceMargin, ev.wallPeak));
verifyEqual(testCase, result.truth.mode(end), result.controllerParams.modeFinish);
verifyGreaterThan(testCase, ev.clearanceMargin, 0.010);
verifyLessThan(testCase, ev.rmseZ, 0.05);
verifyLessThan(testCase, max(ev.peakLegPower), result.params.legPowerMax);
end

function testSensorOnlyControlBoundary(testCase)
rootDir = fileparts(fileparts(mfilename('fullpath')));
controllerSource = fileread(fullfile(rootDir, 'control', 'updateFrameController.m'));
estimatorSource = fileread(fullfile(rootDir, 'estimation', 'updateFrameEstimator.m'));

verifyFalse(testCase, contains(controllerSource, 'result.truth'));
verifyFalse(testCase, contains(controllerSource, 'framePlantDeriv'));
verifyFalse(testCase, contains(controllerSource, 'normalForce'));
verifyFalse(testCase, contains(estimatorSource, 'result.truth'));
verifyFalse(testCase, contains(estimatorSource, 'framePlantDeriv'));
end

function testSimulinkClosedLoop(testCase)
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'simulink'));

result = run_tachikoma_frame_closed_loop(1, 6.0, false, false);
verifyTrue(testCase, result.evaluation.success);
verifyEqual(testCase, result.truth.mode(end), result.controllerParams.modeFinish);
verifyGreaterThan(testCase, result.evaluation.clearanceMargin, 0.010);
verifyLessThan(testCase, result.evaluation.wallPeak, 150.0);
end
