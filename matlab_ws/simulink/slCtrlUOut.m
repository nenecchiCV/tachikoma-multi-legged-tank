function y = slCtrlUOut(in)
%SLCTRLUOUT Extract actuator command from controller output vector.
y = in(13:18);
end
