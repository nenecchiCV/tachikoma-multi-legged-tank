function [xdot, info] = framePlantDeriv(x, u, p)
%FRAMEPLANTDERIV Continuous dynamics of the reduced-order frame plant.
%   Inputs are leg-pair extension forces P, horizontal leg forces T, and
%   wheel traction forces Fw in the order [Pf; Pr; Tf; Tr; Fwf; Fwr].

geom = frameGeometry(x, p);

N = zeros(2, 1);
groundH = zeros(2, 1);
wallForce = zeros(2, 1);
rollingForce = zeros(2, 1);

for i = 1:2
    xf = geom.footPos(1, i);
    zf = geom.footPos(2, i);
    vxf = geom.footVel(1, i);
    vzf = geom.footVel(2, i);

    if xf >= p.stepX
        groundH(i) = p.stepHeight;
    else
        groundH(i) = 0.0;
    end

    penetration = groundH(i) - zf;
    if penetration > 0
        N(i) = max(0, p.groundK * penetration - p.groundC * vzf);
    else
        N(i) = 0;
    end

    % Vertical riser contact. The foot point represents the ground contact;
    % footRadius approximates the foremost extent of the wheel for impact.
    if zf < p.stepHeight - 0.005 && xf < p.stepX + 0.12
        wallPenetration = xf + p.footRadius - p.stepX;
        if wallPenetration > 0
            wallForce(i) = -p.wallK * wallPenetration - p.wallC * max(vxf, 0);
            wallForce(i) = min(0, wallForce(i));
        end
    end

    if N(i) > 0
        rollingForce(i) = -p.rollC * vxf;
    end
end

% Actuator saturation from the force-speed envelope.
pAct = [x(15); x(16)];
tAct = [x(17); x(18)];
fwAct = [x(19); x(20)];

pCmd = [u(1); u(2)];
tCmd = [u(3); u(4)];
fwCmd = [u(5); u(6)];

pCmdSat = zeros(2, 1);
pPosLimit = zeros(2, 1);
pNegLimit = zeros(2, 1);
for i = 1:2
    extensionSpeed = max(geom.legExtRate(i), 0);
    powerLimitedForce = p.legPowerMax / max(extensionSpeed, 0.15);
    pPosLimit(i) = min(p.legForceStaticMax, powerLimitedForce);
    if extensionSpeed >= p.legExtendSpeedMax
        pPosLimit(i) = 0;
    end
    pNegLimit(i) = p.legForceNegativeMax;
    pCmdSat(i) = min(max(pCmd(i), -pNegLimit(i)), pPosLimit(i));
end

tCmdSat = min(max(tCmd, -p.legHorizontalMax), p.legHorizontalMax);
fwCmdSat = zeros(2, 1);
fwLimit = zeros(2, 1);
for i = 1:2
    fwLimit(i) = min(p.wheelForceMax, p.muWheel * N(i));
    fwCmdSat(i) = min(max(fwCmd(i), -fwLimit(i)), fwLimit(i));
end

xdot = zeros(20, 1);
xdot(15) = (pCmdSat(1) - pAct(1)) / p.actTauP;
xdot(16) = (pCmdSat(2) - pAct(2)) / p.actTauP;
xdot(17) = (tCmdSat(1) - tAct(1)) / p.actTauT;
xdot(18) = (tCmdSat(2) - tAct(2)) / p.actTauT;
xdot(19) = (fwCmdSat(1) - fwAct(1)) / p.actTauW;
xdot(20) = (fwCmdSat(2) - fwAct(2)) / p.actTauW;

% Leg end-stop forces. Positive P increases leg separation.
endStopForce = zeros(2, 1);
for i = 1:2
    len = geom.legLen(i);
    rate = geom.legExtRate(i);
    if len > p.legMax
        endStopForce(i) = -p.endStopK * (len - p.legMax) - p.endStopD * rate;
    elseif len < p.legMin
        endStopForce(i) = p.endStopK * (p.legMin - len) - p.endStopD * rate;
    end
end

pTotal = pAct + endStopForce;

bodyFx = 0;
bodyFz = 0;
pitchMoment = 0;
footFx = zeros(2, 1);
footFz = zeros(2, 1);

for i = 1:2
    % Internal Cartesian leg force. Positive T pushes the foot forward and
    % the body backward. Positive P pushes the foot downward and body upward.
    footFx(i) = tAct(i) + fwAct(i) + wallForce(i) + rollingForce(i);
    footFz(i) = -pTotal(i) + N(i);

    bodyFx = bodyFx - tAct(i);
    bodyFz = bodyFz + pTotal(i);

    rx = geom.hipRel(1, i);
    rz = geom.hipRel(2, i);
    pitchMoment = pitchMoment + rx * pTotal(i) + rz * tAct(i);
end

% Translational damping terms.
bodyFx = bodyFx - p.bodyDragX * x(4);
bodyFz = bodyFz - p.bodyDragZ * x(5);

ax = bodyFx / p.mBody;
az = bodyFz / p.mBody - p.g;
alpha = pitchMoment / p.inertiaPitch;

footAx = footFx / p.mFootPair;
footAz = footFz / p.mFootPair - p.g;

% Kinematic state derivatives.
xdot(1) = x(4);
xdot(2) = x(5);
xdot(3) = x(6);
xdot(4) = ax;
xdot(5) = az;
xdot(6) = alpha;
xdot(7) = x(9);
xdot(8) = x(10);
xdot(9) = footAx(1);
xdot(10) = footAz(1);
xdot(11) = x(13);
xdot(12) = x(14);
xdot(13) = footAx(2);
xdot(14) = footAz(2);

info = struct();
info.geom = geom;
info.normalForce = N;
info.groundHeight = groundH;
info.wallForce = wallForce;
info.rollingForce = rollingForce;
info.endStopForce = endStopForce;
info.legForceTotal = pTotal;
info.legPower = pAct .* max(geom.legExtRate, 0);
info.pCmdSat = pCmdSat;
info.pPosLimit = pPosLimit;
info.pNegLimit = pNegLimit;
info.tCmdSat = tCmdSat;
info.fwCmdSat = fwCmdSat;
info.fwLimit = fwLimit;
info.bodyAcc = [ax; az];
info.bodyAlpha = alpha;
info.footAcc = [footAx(:).'; footAz(:).'];
info.contact = N > p.contactThreshold;
end
