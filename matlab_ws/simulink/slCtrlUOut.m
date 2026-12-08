function y = slCtrlUOut(in)
%SLCTRLUOUT Extract actuator command from controller output vector.
y = in(12:17);
end
