function spec = evaluate_takeoff_ballistic_spec(options)
%EVALUATE_TAKEOFF_BALLISTIC_SPEC Evaluate rigid-body takeoff-state feasibility.
%   The model is intentionally simple and evaluation-only: the body follows a
%   point-mass ballistic trajectory, pitch evolves linearly, and the feet
%   follow the nominal flight length/swing schedule relative to the hips.
%   It formalizes the S3-1 takeoff-state specification; it is not a substitute
%   for the coupled multibody simulation.

if nargin < 1
    options = struct();
end
if ~isfield(options, 'xLiftoff')
    options.xLiftoff = 2.55;
end
if ~isfield(options, 'zLiftoff')
    options.zLiftoff = 0.39;
end

p = tachikomaFrameParams();
cp = tachikomaControllerParams('multibody');

dt = 0.0005;
tMax = 0.85;
t = (0:dt:tMax).';

vxGrid = 0.80:0.05:1.40;
vzGrid = 2.50:0.02:4.20;
thetaCases = [-0.10, 0.0, 0.10];
omegaCases = [-0.50, 0.0, 0.50];

rows = struct('vx', {}, 'vzMin', {}, 'marginAtVz33', {}, ...
    'rearCrossTime', {}, 'rearClearance', {}, 'rearLandMargin', {});
for vx = vxGrid
    best = struct('vz', NaN, 'marginAtVz33', NaN, 'rearCrossTime', NaN, ...
        'rearClearance', NaN, 'rearLandMargin', NaN);
    for vz = vzGrid
        trial = evaluateNominalCase(vx, vz, 0.0, 0.0, t, options, p, cp);
        if trial.feasible && isnan(best.vz)
            best.vz = vz;
            best.rearCrossTime = trial.rearCrossTime;
            best.rearClearance = trial.rearClearance;
            best.rearLandMargin = trial.rearLandMargin;
        end
    end
    trial33 = evaluateNominalCase(vx, vzGrid(abs(vzGrid - 3.3) < 1e-9), 0.0, 0.0, t, options, p, cp);
    best.marginAtVz33 = min(trial33.frontClearance, trial33.rearClearance) - 0.051;
    rows(end+1) = struct('vx', vx, 'vzMin', best.vz, ...
        'marginAtVz33', best.marginAtVz33, 'rearCrossTime', best.rearCrossTime, ...
        'rearClearance', best.rearClearance, 'rearLandMargin', best.rearLandMargin); %#ok<AGROW>
end

% Sensitivity around the nominal center. Positive pitch raises the front hip
% and lowers the rear hip; positive pitch rate therefore mainly reduces rear
% clearance late in the crossing window.
sensitivity = struct('theta', {}, 'omega', {}, 'vzMinAtVx10', {}, ...
    'frontClearance', {}, 'rearClearance', {}, 'feasibleAtVx10Vz33', {});
for theta0 = thetaCases
    for omega0 = omegaCases
        vzMin = NaN;
        centerTrial = evaluateNominalCase(1.0, 3.3, theta0, omega0, t, options, p, cp);
        for vz = vzGrid
            trial = evaluateNominalCase(1.0, vz, theta0, omega0, t, options, p, cp);
            if trial.feasible
                vzMin = vz;
                break;
            end
        end
        sensitivity(end+1) = struct('theta', theta0, 'omega', omega0, ...
            'vzMinAtVx10', vzMin, 'frontClearance', centerTrial.frontClearance, ...
            'rearClearance', centerTrial.rearClearance, ...
            'feasibleAtVx10Vz33', centerTrial.feasible); %#ok<AGROW>
    end
end

spec = struct();
spec.options = options;
spec.parameters = struct('stepX', p.stepX, 'stepHeight', p.stepHeight, ...
    'hipX', p.hipX, 'footRadius', p.footRadius, 'clearanceRequired', 0.051, ...
    'edgeMarginRequired', 0.030);
spec.nominal = rows;
spec.sensitivity = sensitivity;
spec.recommended = struct('vxRange', [0.9, 1.2], 'vzMin', 3.3, ...
    'absThetaMax', 0.1, 'absOmegaMax', 0.5);

fprintf('S3-1 rigid ballistic takeoff specification (theta=0, omega=0)\n');
fprintf(' vx [m/s]  vzmin [m/s]  margin@vz3.3 [m]  rearCross [s]  rearClear [m]\n');
for k = 1:numel(rows)
    fprintf(' %8.2f  %11.2f  %17.3f  %13.3f  %13.3f\n', ...
        rows(k).vx, rows(k).vzMin, rows(k).marginAtVz33, ...
        rows(k).rearCrossTime, rows(k).rearClearance);
end
fprintf('\nSensitivity at vx=1.0, vz=3.3\n');
fprintf(' theta0  omega0  vzmin  frontClear  rearClear  feasible\n');
for k = 1:numel(sensitivity)
    fprintf(' %6.2f  %6.2f  %5.2f  %10.3f  %9.3f  %d\n', ...
        sensitivity(k).theta, sensitivity(k).omega, sensitivity(k).vzMinAtVx10, ...
        sensitivity(k).frontClearance, sensitivity(k).rearClearance, ...
        sensitivity(k).feasibleAtVx10Vz33);
end
end

function trial = evaluateNominalCase(vx, vz, theta0, omega0, t, options, p, cp)
x0 = options.xLiftoff;
z0 = options.zLiftoff;
x = x0 + vx * t;
z = z0 + vz * t - 0.5 * p.g * t.^2;
theta = theta0 + omega0 * t;
[len, swingFront, swingRear] = flightSchedule(t, cp);

ct = cos(theta);
st = sin(theta);
footX = [x + p.hipX * ct + swingFront, x - p.hipX * ct + swingRear];
footBottom = [z + p.hipX * st - len - p.footRadius, ...
    z - p.hipX * st - len - p.footRadius];

trial = struct('feasible', false, 'frontClearance', NaN, 'rearClearance', NaN, ...
    'rearCrossTime', NaN, 'rearLandMargin', NaN);
[clearF, crossF] = crossingClearance(t, footX(:,1), footBottom(:,1), p);
[clearR, crossR] = crossingClearance(t, footX(:,2), footBottom(:,2), p);
trial.frontClearance = clearF;
trial.rearClearance = clearR;
if ~isfinite(crossF) || ~isfinite(crossR)
    return;
end
trial.rearCrossTime = crossR;

marginF = landingMargin(t, footX(:,1), footBottom(:,1), crossF, p);
marginR = landingMargin(t, footX(:,2), footBottom(:,2), crossR, p);
trial.rearLandMargin = marginR;
trial.feasible = clearF >= 0.051 && clearR >= 0.051 && ...
    marginF >= 0.030 && marginR >= 0.030;
end

function [len, swingFront, swingRear] = flightSchedule(t, cp)
len = zeros(size(t));
swingFront = zeros(size(t));
swingRear = zeros(size(t));
for k = 1:numel(t)
    tk = t(k);
    if tk < cp.flightRetractTime
        len(k) = 0.39 - (0.39 - cp.flightRetractLen) * tk / max(cp.flightRetractTime, 1e-6);
    elseif tk < cp.flightExtendEndTime
        s = (tk - cp.flightRetractTime) / (cp.flightExtendEndTime - cp.flightRetractTime);
        len(k) = cp.flightRetractLen + ...
            (cp.flightLandLen - cp.flightRetractLen) * 0.5 * (1 - cos(pi * s));
    else
        len(k) = cp.flightLandLen;
    end

    if tk < 0.10
        swingFront(k) = 0.0;
        swingRear(k) = 0.0;
    elseif tk < 0.26
        s = (tk - 0.10) / 0.16;
        swingFront(k) = cp.flightFootForward * 0.5 * (1 - cos(pi * s));
        swingRear(k) = cp.flightFootForwardRear * 0.5 * (1 - cos(pi * s));
    else
        swingFront(k) = cp.flightFootForward;
        swingRear(k) = cp.flightFootForwardRear;
    end
end
end

function [clearance, crossTime] = crossingClearance(t, footX, footBottom, p)
idx = find(footX >= p.stepX, 1, 'first');
if isempty(idx) || idx == 1
    clearance = NaN;
    crossTime = NaN;
    return;
end
x0 = footX(idx-1);
x1 = footX(idx);
z0 = footBottom(idx-1);
z1 = footBottom(idx);
a = (p.stepX - x0) / max(x1 - x0, 1e-12);
zCross = z0 + a * (z1 - z0);
clearance = zCross - p.stepHeight;
crossTime = t(idx-1) + a * (t(idx) - t(idx-1));
end

function margin = landingMargin(t, footX, footBottom, crossTime, p)
after = find(t > crossTime & footBottom <= p.stepHeight, 1, 'first');
if isempty(after) || after == 1
    margin = Inf;
    return;
end
z0 = footBottom(after-1) - p.stepHeight;
z1 = footBottom(after) - p.stepHeight;
a = z0 / max(z0 - z1, 1e-12);
xLand = footX(after-1) + a * (footX(after) - footX(after-1));
margin = xLand - p.stepX;
end
