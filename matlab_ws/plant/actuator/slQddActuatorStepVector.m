function y = slQddActuatorStepVector(u)
%SLQDDACTUATORSTEPVECTOR Simulink vector wrapper for the QDD actuator.
%   u = [tauCmd; omega; tauState; variant; dt; frictionScale; wheelFrictionScale].
%   variant 1=GIM8108-8, 2=GIM6010-8, 3=GM3506-2Hub, 4=RepeatMax24-27Hub.
if u(4) == 4
    p = qddActuatorParams('RepeatMax24-27Hub');
elseif u(4) == 3
    p = qddActuatorParams('GM3506-2Hub');
elseif u(4) == 2
    p = qddActuatorParams('GIM6010-8');
else
    p = qddActuatorParams('GIM8108-8');
end
frictionScale = 1.0;
if numel(u) >= 6
    frictionScale = u(6);
end
if numel(u) >= 7 && u(4) >= 3
    frictionScale = frictionScale * u(7);
end
[tauNext, info] = qddActuatorStep(u(3), u(1), u(2), u(5), p, frictionScale);
y = [info.tauOutput; tauNext; info.tauLimit; info.power];
end
