function v = slPackFrameMeasurement3D(meas)
%SLPACKFRAMEMEASUREMENT3D Pack the 3-D measurement bus into a numeric vector.
%   Matrix-valued encoder signals use MATLAB column-major order, matching the
%   flat vector produced by Simulink signal concatenation.

v = zeros(46, 1);
v(1) = meas.t;
v(2:4) = meas.imuAccel;
v(5:7) = meas.imuGyro;
v(8:19) = reshape(meas.jointPosition, [], 1);
v(20:31) = reshape(meas.jointVelocity, [], 1);
v(32:35) = meas.wheelSpeed;
v(36:39) = meas.footNormalForce;
v(40:43) = double(meas.footContact);
v(44) = meas.stepDistance;
if ~isfinite(v(44))
    v(44) = 999999.0;
end
v(45) = meas.stepHeight;
v(46) = double(meas.stepValid);
end
