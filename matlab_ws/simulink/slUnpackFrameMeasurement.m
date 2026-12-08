function meas = slUnpackFrameMeasurement(v)
%SLUNPACKFRAMEMEASUREMENT Unpack a numeric sensor measurement vector.

meas = struct();
meas.t = v(1);
meas.imuAccel = v(2:3);
meas.imuGyro = v(4);
meas.legLen = v(5:6);
meas.legAng = v(7:8);
meas.legLenRate = v(9:10);
meas.legAngRate = v(11:12);
meas.contact = logical(v(13:14));
meas.wheelSpeed = v(15:16);
meas.wheelValid = logical(v(17:18));
meas.stepValid = logical(v(19));
meas.stepDist = v(20);
if meas.stepDist >= 999999.0
    meas.stepDist = inf;
end
meas.stepHeight = v(21);
end
