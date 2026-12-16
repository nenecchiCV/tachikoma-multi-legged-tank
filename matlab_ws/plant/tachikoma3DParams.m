function p = tachikoma3DParams()
%TACHIKOMA3DPARAMS Geometry and sensor parameters for the 4-leg 3-D model.
%   Noise and step-sensor values are extended from the planar frame sensor
%   parameter set; lateral channels reuse the corresponding planar magnitudes.

frame = tachikomaFrameParams();
p = struct();
p.g = 9.80665;
p.skeleton = frame.skeleton;
p.stepX = frame.stepX;
p.stepHeight = frame.stepHeight;
p.stepSensorX = frame.stepSensorX;
p.stepSensorRange = frame.stepSensorRange;
p.stepSensorRate = frame.stepSensorRate;
p.stepEdgeMargin = 0.08;

p.imuAccelNoise = frame.imuAccelNoise;
p.imuGyroNoise = frame.imuGyroNoise;
p.imuAccelBias = [frame.imuAccelBias(1); 0.0; frame.imuAccelBias(2)];
p.imuGyroBias = [0.0; frame.imuGyroBias; 0.0];
p.jointPositionNoise = frame.legAngNoise;
p.jointVelocityNoise = frame.legAngRateNoise;
p.wheelSpeedNoise = frame.wheelSpeedNoise / frame.skeleton.geometry.wheelRadius;
p.footForceNoise = frame.footForceNoise / sqrt(2);
p.stepDistNoise = frame.stepDistNoise;
p.stepHeightNoise = frame.stepHeightNoise;
p.contactThreshold = 0.5 * frame.contactThreshold;
p.wheelRadius = frame.skeleton.geometry.wheelRadius;
p.wheelOdometryCorrectionGain = 120.0;
p.contactVelocityCorrectionGain = 30.0;
p.contactHeightVelocityCorrectionGain = 10.0;
p.contactAccelTrust = 1.0;
end
