function geom = frameGeometry(x, p)
%FRAMEGEOMETRY Kinematic quantities of the planar frame plant.
%   State ordering:
%   1 x, 2 z, 3 theta, 4 vx, 5 vz, 6 omega,
%   7 xf, 8 zf, 9 vxf, 10 vzf,
%   11 xr, 12 zr, 13 vxr, 14 vzr,
%   15 Pf, 16 Pr, 17 Tf, 18 Tr, 19 Fwf, 20 Fwr.

ct = cos(x(3));
st = sin(x(3));
R = [ct, -st; st, ct];
omega = x(6);

hipX = [p.hipX; -p.hipX];
footX = [x(7); x(11)];
footZ = [x(8); x(12)];
footVX = [x(9); x(13)];
footVZ = [x(10); x(14)];

geom = struct();
geom.hip = zeros(2, 2);      % columns: front, rear; rows x/z
geom.hipVel = zeros(2, 2);
geom.hipRel = zeros(2, 2);
geom.legVec = zeros(2, 2);
geom.legLen = zeros(2, 1);
geom.legUnit = zeros(2, 2);
geom.legAngleBody = zeros(2, 1);
geom.legAngleWorld = zeros(2, 1);
geom.legExtRate = zeros(2, 1);
geom.footPos = [footX(:).'; footZ(:).'];
geom.footVel = [footVX(:).'; footVZ(:).'];

for i = 1:2
    hipRelBody = [hipX(i); p.hipZ];
    hipRel = R * hipRelBody;
    hip = [x(1); x(2)] + hipRel;
    hipVel = [x(4); x(5)] + omega * [-hipRel(2); hipRel(1)];
    legVec = [footX(i); footZ(i)] - hip;
    len = max(norm(legVec), 1e-6);
    unit = legVec / len;
    relVel = [footVX(i); footVZ(i)] - hipVel;

    legBody = R.' * legVec;
    geom.hip(:, i) = hip;
    geom.hipVel(:, i) = hipVel;
    geom.hipRel(:, i) = hipRel;
    geom.legVec(:, i) = legVec;
    geom.legLen(i) = len;
    geom.legUnit(:, i) = unit;
    geom.legAngleBody(i) = atan2(legBody(1), -legBody(2));
    geom.legAngleWorld(i) = atan2(legVec(1), -legVec(2));
    geom.legExtRate(i) = relVel.' * unit;
end

geom.R = R;
geom.bodyPos = [x(1); x(2)];
geom.bodyVel = [x(4); x(5)];
geom.theta = x(3);
geom.omega = omega;
end
