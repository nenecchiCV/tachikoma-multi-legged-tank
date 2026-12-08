function y = slCtrlStateOut(in)
%SLCTRLSTATEOUT Extract next controller state from controller output vector.
y = in(1:11);
end
