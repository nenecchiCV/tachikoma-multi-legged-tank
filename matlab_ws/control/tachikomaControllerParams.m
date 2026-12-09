function cp = tachikomaControllerParams(variant)
%TACHIKOMACONTROLLERPARAMS Tunable parameters for the step-jump controller.
%   cp = TACHIKOMACONTROLLERPARAMS() returns the nominal gains used by the
%   reduced-order frame plant (Stage 1 MIL). TACHIKOMACONTROLLERPARAMS(
%   'multibody') applies the planar-multibody overrides: wheel traction at
%   ground level generates a real nose-up pitch moment that the reduced-order
%   model does not capture, so the stance force split gets a contact-weighted
%   feedforward term and stronger pitch damping.

% Mode enumeration.
cp.modeDrive = 1;
cp.modeCrouch = 2;
cp.modeBoost = 3;
cp.modeFlight = 4;
cp.modeLand = 5;
cp.modeFinish = 6;
cp.modeFault = 7;

% Mission and longitudinal motion.
cp.vDrive = 1.8;             % m/s
cp.vJump = 1.55;             % m/s
cp.vLand = 0.7;              % m/s
cp.triggerDist = 0.70;       % m, measured forward of the body-mounted sensor
cp.wheelKp = 18.0;           % N per (m/s), total traction gain
cp.wheelForceTotalMax = 44;  % N
cp.wheelPitchMomentFF = 0.0; % fraction of z*fwTotal feedforwarded to stance bias
cp.wheelPitchFFMax = 0.0;    % N m, cap on the traction-moment feedforward
cp.jumpWheelForceMax = 44;   % N, traction cap during crouch/boost

% Stance height and pitch control.
cp.zCrouch = 0.224;          % m body height target at deepest crouch
cp.crouchPitchTarget = 0.0;  % rad, pitch target while crouching
cp.crouchTime = 0.19;        % s
cp.crouchTimeout = 0.29;     % s
cp.heightKp = 130.0;         % 1/s^2 equivalent acceleration gain
cp.heightKd = 18.0;          % 1/s equivalent damping gain
cp.pitchKp = 7.0;            % N m/rad desired moment gain
cp.pitchKd = 1.0;            % N m s/rad
cp.azMinDrive = -8.0;        % m/s^2
cp.azMaxDrive = 18.0;        % m/s^2
cp.azMinCrouch = -7.0;
cp.azMaxCrouch = 24.0;
cp.azMinLand = -8.0;
cp.azMaxLand = 26.0;

% Boost control.
cp.vLiftTarget = 3.40;       % m/s estimated vertical velocity target
cp.boostKv = 80.0;           % acceleration gain per velocity error
cp.boostAzMin = 2.0;         % m/s^2
cp.boostAzMax = 45.0;        % m/s^2
cp.boostTimeout = 0.25;      % s
cp.boostPitchTarget = 0.0;   % rad
cp.boostMinFrontFrac = 0.0;  % minimum front-leg force share during boost
cp.boostMaxImbalance = 1.0;  % max |pf-pr| as a fraction of total force
cp.jumpFootBack = 0.0;       % m, foot-behind-hip target during crouch/boost

% Flight leg kinematics.
cp.flightRetractLen = 0.232; % m
cp.flightLandLen = 0.320;    % m
cp.flightRetractTime = 0.10; % s
cp.flightExtendEndTime = 0.30; % s
cp.minFlightTime = 0.12;     % s
cp.flightFootForward = 0.085; % m, body-relative forward target after rise
cp.lenKpFlight = 110.0;      % N/m
cp.lenKdFlight = 12.0;       % N s/m

% Landing and finish.
cp.landAbsorbTime = 0.14;    % s
cp.landAbsorbLen = 0.285;    % m body height above upper terrain
cp.landSettleTime = 0.8;     % s
cp.landPitchTarget = 0.0;    % rad
cp.landPitchKd = 1.0;        % N m s/rad, pitch damping during LAND
cp.singleFrontKp = 0.0;      % 1/rad, front-only contact force backoff
cp.singleFrontKd = 0.0;      % s/rad
cp.singleRearKp = 0.0;       % 1/rad, rear-only contact force backoff
cp.singleRearKd = 0.0;       % s/rad

% Horizontal leg positioning.
cp.swingKpStance = 85.0;     % N/m per leg pair
cp.swingKdStance = 12.0;     % N s/m per leg pair
cp.swingKpFlight = 170.0;
cp.swingKdFlight = 22.0;

% Fault thresholds using estimated quantities.
cp.maxAbsPitch = 0.65;       % rad
cp.maxAbsHeightError = 0.35; % m

if nargin >= 1 && strcmpi(variant, 'multibody')
    % The wheel motors (GIM6010-8, 420 rpm on r=0.03 m wheels) cap the real
    % surface speed near 1.3 m/s, so cruise and takeoff targets are lowered
    % and the step trigger is tightened to shorten the required flight range.
    cp.wheelPitchMomentFF = 0.6;
    cp.wheelPitchFFMax = 5.0;
    cp.pitchKd = 3.0;
    cp.vDrive = 1.15;
    cp.vJump = 1.10;
    cp.triggerDist = 0.25;
    % Stronger extension and a higher liftoff target to keep the feet above
    % the 0.45 m clearance line across the flight window.
    cp.vLiftTarget = 4.0;
    cp.boostAzMax = 55.0;
    cp.azMaxCrouch = 28.0;
    cp.boostMinFrontFrac = 0.25;
    cp.boostMaxImbalance = 0.10;
    % Exit the boost slightly nose-down: the open-loop flight otherwise
    % carries the +0.5 rad nose-up kick into the edge landing.
    cp.boostPitchTarget = 0.0;
    cp.jumpFootBack = -0.03;
    % Keep the front wheel loaded through the crouch so the boost push
    % stays a two-leg event instead of a single-rear-leg kick.
    cp.crouchPitchTarget = -0.15;
    % Slower crouch: the nose-down target needs time to shift load forward
    % onto the front wheel before the boost fires.
    cp.crouchTime = 0.42;
    cp.crouchTimeout = 0.55;
    cp.triggerDist = 0.35;
    % The wheel actuator model's internal friction (coulomb + viscous) eats
    % most of the small wheel torque command, so the commanded force headroom
    % and gain are raised to reach ~1 m/s body speed.
    cp.wheelForceTotalMax = 80;
    cp.wheelKp = 40.0;
    cp.jumpWheelForceMax = 15.0;
    % Edge touchdown lands on the front wheel first: damp the pitch spike
    % harder and shed front-leg force while the nose is still rising.
    cp.landPitchKd = 8.0;
    cp.singleFrontKp = 6.0;
    cp.singleFrontKd = 0.6;
    % Keep the legs tucked through the edge crossing: the front wheel
    % otherwise catches the riser corner (~sX impulse) and cartwheels.
    cp.flightRetractLen = 0.225;
    cp.flightRetractTime = 0.28;
    cp.flightExtendEndTime = 0.44;
    cp.flightFootForward = 0.03;
    cp.flightLandLen = 0.30;
    % The aggressive forward foot swing pumps the body nose-down through
    % the whole flight; slow it so the landing attitude stays reachable.
    cp.swingKpFlight = 60.0;
    cp.swingKdFlight = 15.0;
end
end
