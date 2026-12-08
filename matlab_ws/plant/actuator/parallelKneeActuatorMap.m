function map = parallelKneeActuatorMap(r, rDot, linkLength)
%PARALLELKNEEACTUATORMAP Equal-link parallel-drive leg Jacobian quantities.
%   alpha is the thigh angle from the hip-wheel radial line. For equal motor
%   torque tau at the hip and coaxial knee-drive actuator, vertical leg force
%   is tau/(l sin(alpha)); each motor speed magnitude is rDot/(2l sin(alpha)).

if nargin < 3 || isempty(linkLength)
    linkLength = 0.20;
end
alpha = acos(min(max(r / (2 * linkLength), -1), 1));
sinAlpha = max(sin(alpha), 1e-6);
map = struct('alpha', alpha, 'sinAlpha', sinAlpha, ...
    'motorSpeed', rDot / (2 * linkLength * sinAlpha), ...
    'torquePerMotorPerForce', linkLength * sinAlpha, ...
    'forcePerMotorTorque', 1 / (linkLength * sinAlpha));
end
