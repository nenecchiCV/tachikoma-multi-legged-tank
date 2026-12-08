function y = slQddActuatorStepVector(u)
%SLQDDACTUATORSTEPVECTOR Simulink vector wrapper for the QDD actuator.
%   u = [tauCmd; omega; tauState; variant; dt]. variant 1=GIM8108-8, 2=GIM6010-8.
if u(4) == 2
    p = qddActuatorParams('GIM6010-8');
else
    p = qddActuatorParams('GIM8108-8');
end
[tauNext, info] = qddActuatorStep(u(3), u(1), u(2), u(5), p);
y = [info.tauOutput; tauNext; info.tauLimit; info.power];
end
