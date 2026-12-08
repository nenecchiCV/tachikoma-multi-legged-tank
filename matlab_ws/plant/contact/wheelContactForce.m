function [normalForce, tangentForce, penetration] = wheelContactForce(z, vz, vx, groundHeight, c)
%WHEELCONTACTFORCE Smooth penalty wheel-ground contact for a point-wheel proxy.
if nargin < 5
    c = tachikomaContactParams();
end
penetration = groundHeight + c.wheelRadius - z;
if penetration <= -c.groundTransitionWidth
    scale = 0.0;
    penetration = 0.0;
elseif penetration <= 0
    q = penetration / c.groundTransitionWidth + 1;
    scale = q^2 * (3 - 2 * q);
    penetration = 0.0;
else
    scale = 1.0;
end
rawNormal = max(0, c.groundStiffness * penetration - c.groundDamping * vz);
normalForce = scale * rawNormal;
mu = c.muDynamic + (c.muStatic - c.muDynamic) * exp(-abs(vx) / c.frictionCriticalVelocity);
tangentForce = -mu * normalForce * tanh(vx / c.frictionCriticalVelocity);
end
