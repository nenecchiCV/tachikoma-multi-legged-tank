function y = slPlanarForceCommandVector(in)
%SLPLANARFORCECOMMANDVECTOR Convert controller pair forces and encoders to torque commands.
%   in = [uReduced(6); sens(W); thetaEst(1)]. The encoder values are converted
%   from relative knee readings to ideal absolute knee coordinates before use.
%   thetaEst is the estimated body pitch (estimator output element 3); it is a
%   measurement-side estimate, never plant truth. y is
%   [hipRoll(4); hipPitch(4); knee(4); wheel(4)] in command-bus order.
u = in(1:6);
v = in(7:end-1);
thetaEst = in(end);
q = [v(7), v(7) + v(8); v(9), v(9) + v(10)];
cmd = planarForceCommandToJointBus(u, q, [], [], thetaEst);
y = [cmd.hipRollTorqueCmd; cmd.hipPitchTorqueCmd; cmd.kneeTorqueCmd; cmd.wheelTorqueCmd];
end
