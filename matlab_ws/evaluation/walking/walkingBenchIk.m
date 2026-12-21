function q = walkingBenchIk(target, L)
%WALKINGBENCHIK Newton-Raphson IK for the 3-DOF bench leg.
q = [0, deg2rad(15), deg2rad(55)];
for iter = 1:50
    lk = jointToLeg3D(q, [0 0 0], L);
    err = target(:).' - lk.position;
    if norm(err) < 1e-10
        break;
    end
    J = lk.jacobian;
    q = q + (pinv(J) * err.').';
end
end
