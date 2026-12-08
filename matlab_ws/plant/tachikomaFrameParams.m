function p = tachikomaFrameParams()
%TACHIKOMAFRAMEPARAMS Parameters for the reduced-order planar frame plant.
%   The model represents the structural frame without the exterior shell.
%   Front and rear left/right leg pairs are lumped into two effective legs.

p.g = 9.81;

% Mass properties. The 8.0 kg budget in docs/plan/03 includes about 0.8 kg
% of non-structural exterior shell. This frame-only model uses 7.2 kg.
p.mBody = 6.6;          % kg, frame, hip actuators, battery, electronics
p.mFootPair = 0.3;      % kg per effective front/rear leg pair
p.inertiaPitch = 0.11;  % kg m^2, pitch inertia about body CoM

% Geometry (sagittal plane).
p.hipX = 0.18;          % m, front/rear hip offset from body CoM
p.hipZ = 0.0;           % m, hip height relative to body CoM
p.legMin = 0.22;        % m, minimum hip-to-wheel contact length
p.legNom = 0.31;        % m, nominal rolling leg length
p.legMax = 0.39;        % m, maximum hip-to-wheel contact length
p.footRadius = 0.03;    % m, used only for riser collision clearance

% Ground and contact.
p.groundK = 18000;      % N/m per effective leg pair
p.groundC = 260;        % N s/m per effective leg pair
p.wallK = 12000;        % N/m
p.wallC = 120;          % N s/m
p.rollC = 1.2;          % N s/m rolling resistance while in contact
p.muWheel = 0.8;        % traction friction coefficient

% Leg end stops.
p.endStopK = 3000;      % N/m
p.endStopD = 80;        % N s/m

% Effective actuator limits for one front/rear leg pair (two physical legs).
% The values are derived from the 11--22 Nm QDD class in docs/plan/02:
% roughly 120 N static extension force and 280 W peak mechanical power per
% physical leg, applied conservatively as 240 N and 560 W per pair.
p.actTauP = 0.004;      % s, leg extension force actuator lag
p.actTauT = 0.004;      % s, horizontal leg force actuator lag
p.actTauW = 0.004;      % s, wheel traction actuator lag
p.legForceStaticMax = 240;   % N per leg pair, positive extension
p.legPowerMax = 560;         % W per leg pair, positive mechanical power
p.legExtendSpeedMax = 4.5;   % m/s extension speed where push force reaches zero
p.legForceNegativeMax = 30;  % N per leg pair, retraction force in flight
p.legHorizontalMax = 35;     % N per leg pair
p.wheelForceMax = 25;        % N per wheel pair before friction limit

% Small translational damping terms represent bearing loss and aerodynamic drag.
p.bodyDragX = 1.0;      % N s/m
p.bodyDragZ = 0.5;      % N s/m

% Terrain scenario.
p.stepX = 3.0;          % m, vertical riser position
p.stepHeight = 0.40;    % m, self-height class step

% Sensor mounting and noise.
p.stepSensorX = 0.25;       % m forward of body CoM
p.stepSensorRange = 2.2;    % m
p.stepSensorRate = 50;      % Hz
p.imuAccelNoise = 0.12;     % m/s^2, 1 sigma
p.imuGyroNoise = 0.004;     % rad/s, 1 sigma
p.imuAccelBias = [0.025; -0.020]; % m/s^2, body x/z
p.imuGyroBias = 0.0015;     % rad/s
p.legLenNoise = 0.0015;     % m
p.legAngNoise = 0.004;      % rad
p.legLenRateNoise = 0.008;  % m/s
p.legAngRateNoise = 0.03;   % rad/s
p.wheelSpeedNoise = 0.025;  % m/s
p.footForceNoise = 1.5;     % N
p.stepDistNoise = 0.012;    % m
p.stepHeightNoise = 0.010;  % m
p.contactThreshold = 4.0;   % N
end
