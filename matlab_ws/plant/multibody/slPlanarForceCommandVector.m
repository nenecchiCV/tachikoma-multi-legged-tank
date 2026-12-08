function y = slPlanarForceCommandVector(in)
%SLPLANARFORCECOMMANDVECTOR Convert controller pair forces and encoders to torque commands.
%   in = [uReduced(6); sens(57)]. The encoder values are converted from
%   relative knee readings to ideal absolute knee coordinates before use.
%   y = [hipRoll(4); hipPitch(4); knee(4); wheel(4)] in command-bus order.
u = in(1:6);
v = in(7:63);
q = [v(7), v(7) + v(8); v(9), v(9) + v(10)];
cmd = planarForceCommandToJointBus(u, q);
y = [cmd.hipRollTorqueCmd; cmd.hipPitchTorqueCmd; cmd.kneeTorqueCmd; cmd.wheelTorqueCmd];
end
