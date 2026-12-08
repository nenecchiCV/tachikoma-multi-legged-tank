function v = slPackFrameMeasurement(meas)
%SLPACKFRAMEMEASUREMENT Pack sensor measurements into a numeric vector.

v = zeros(21, 1);
v(1) = meas.t;
v(2:3) = meas.imuAccel;
v(4) = meas.imuGyro;
v(5:6) = meas.legLen;
v(7:8) = meas.legAng;
v(9:10) = meas.legLenRate;
v(11:12) = meas.legAngRate;
v(13:14) = double(meas.contact);
v(15:16) = meas.wheelSpeed;
v(17:18) = double(meas.wheelValid);
v(19) = double(meas.stepValid);
v(20) = meas.stepDist;
if ~isfinite(v(20))
    v(20) = 999999.0; % finite sentinel required by Interpreted MATLAB Function blocks
end
v(21) = meas.stepHeight;
end
