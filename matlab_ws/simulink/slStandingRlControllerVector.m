function outVec = slStandingRlControllerVector(in)
%SLSTANDINGRLCONTROLLERVECTOR Vector-input wrapper for the RL controller.
%   in = [ctrlVec(48); estVec(486); measVec(46); time].
%   out = [ctrlNextVec(48); torque16(16); policyUpdated(1); estop(1)] = 66 wide.
%   The estimator output struct is reconstructed from the packed filter
%   state; joint encoders and IMU gyro reach the controller through the
%   measurement vector exactly as the observation-interface spec requires.

ctrlVec = in(1:48);
estVec = in(49:534);
measVec = in(535:580);

ctrl = slUnpackStandingRlController(ctrlVec);
odometer = slUnpackWalkingEstimator(estVec).odometer;
estOut = struct('position', odometer.position, 'velocity', odometer.velocity, ...
    'euler', odometer.euler);
meas = slUnpackFrameMeasurement3D(measVec);

[ctrlNext, torque16, info] = updateStandingRlController(ctrl, estOut, meas, 0.0005);
outVec = [slPackStandingRlController(ctrlNext); torque16; ...
    double(info.policyUpdated); double(info.estop)];
end
