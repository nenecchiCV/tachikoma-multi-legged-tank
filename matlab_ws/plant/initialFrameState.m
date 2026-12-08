function x0 = initialFrameState(p)
%INITIALFRAMESTATE Nominal stationary state on flat ground.

x0 = zeros(20, 1);
x0(1) = 0.0;
x0(2) = p.legNom;
x0(3) = 0.0;

% Front and rear effective wheel contact points start directly below the hips.
x0(7) = p.hipX;
x0(8) = 0.0;
x0(11) = -p.hipX;
x0(12) = 0.0;

% Statically consistent initial extension force: each pair supports half of
% the body mass. Foot weight is carried by ground normal force.
x0(15) = 0.5 * p.mBody * p.g;
x0(16) = 0.5 * p.mBody * p.g;
end
