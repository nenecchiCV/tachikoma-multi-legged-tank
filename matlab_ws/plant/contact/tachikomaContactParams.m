function c = tachikomaContactParams()
%TACHIKOMACONTACTPARAMS Contact parameters for one physical wheel.
%   MIL values are specified per two-leg pair; the multibody wheel values are
%   half of those pair values unless noted otherwise.

c.wheelRadius = 0.03;
c.groundStiffness = 9000;      % N/m per wheel, half of MIL pair 18000
c.groundDamping = 130;         % N s/m per wheel, half of MIL pair 260
c.groundTransitionWidth = 2e-4;% m
c.wallStiffness = 6000;        % N/m per wheel, half of MIL 12000
c.wallDamping = 60;            % N s/m per wheel, half of MIL 120
c.wallTransitionWidth = 2e-4;  % m
c.muStatic = 0.84;
c.muDynamic = 0.80;
c.frictionCriticalVelocity = 0.02; % m/s
c.solver = "ode23t";
c.maxStep = 5e-4;
c.relativeTolerance = 1e-5;
c.recommended = "ode23t variable-step, maxStep 5e-4, relTol 1e-5";
end
