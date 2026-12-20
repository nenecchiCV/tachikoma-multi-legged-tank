function y = slTachikomaBodyDisturbance(u)
%SLTACHIKOMABODYDISTURBANCE Time-dependent exogenous body force/torque.
%   Input is [time; params(12)] in simulation coordinates
%   (x-forward, y-up, z-right). Parameter layout:
%   1 enable, 2 forceStart, 3 forceEnd, 4:6 peak force [N],
%   7 torqueStart, 8 torqueEnd, 9:11 peak torque [N m],
%   12 pulse shape (0 rectangular, otherwise half-sine).
%   Output is [Fx Fy Fz Tx Ty Tz]. Negative Fz is a push toward robot-left.

t = u(1);
p = zeros(12, 1);
n = min(12, numel(u) - 1);
if n > 0
    p(1:n) = u(1+1:1+n);
end
y = zeros(6, 1);
if p(1) == 0
    return;
end

forceScale = pulseScale(t, p(2), p(3), p(12));
if forceScale ~= 0.0
    y(1:3) = forceScale * p(4:6);
end
torqueScale = pulseScale(t, p(7), p(8), p(12));
if torqueScale ~= 0.0
    y(4:6) = torqueScale * p(9:11);
end
end

function scale = pulseScale(t, t0, t1, shape)
scale = 0.0;
if t1 <= t0 || t < t0 || t > t1
    return;
end
if shape == 0.0
    scale = 1.0;
else
    scale = sin(pi * (t - t0) / (t1 - t0));
end
end
