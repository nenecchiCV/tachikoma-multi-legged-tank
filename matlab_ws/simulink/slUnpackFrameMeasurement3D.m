function meas = slUnpackFrameMeasurement3D(v)
%SLUNPACKFRAMEMEASUREMENT3D Unpack the 3-D measurement vector.

meas = struct();
meas.t = v(1);
meas.imuAccel = v(2:4);
meas.imuGyro = v(5:7);
meas.jointPosition = reshape(v(8:19), 4, 3);
meas.jointVelocity = reshape(v(20:31), 4, 3);
meas.wheelSpeed = v(32:35);
meas.footNormalForce = v(36:39);
meas.footContact = logical(v(40:43));
meas.stepDistance = v(44);
if meas.stepDistance >= 999999.0
    meas.stepDistance = inf;
end
meas.stepHeight = v(45);
meas.stepValid = logical(v(46));
end
