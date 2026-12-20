function z = slPack3DTruthVector(v)
%SLPACK3DTRUTHVECTOR Pack raw 3-D multibody data as TachikomaTruthBus fields.
%   Raw layout: body rotation matrix (9), body-frame angular velocity (3),
%   body-frame translational acceleration (3), world position (3), world
%   velocity (3), then four 40-element leg vectors. Positions and free-vector
%   truth are output in robot/world x-forward/y-left/z-up coordinates. Body
%   angular velocity is expressed in robot body coordinates. contactNormalForce
%   is the vertical support-normal scalar; contactTangentForce is the full
%   friction vector, and wallContactForce keeps the step-normal vector separate.

Rsim = reshape(v(1:9), 3, 3);
omegaBody = simToRobotVector3D(v(10:12));
pos = simToRobotVector3D(v(16:18));
vel = simToRobotVector3D(v(19:21));
Rrobot = simToRobotRotation3D(Rsim);
quat = rotationMatrixToQuaternion3D(Rrobot);

footPosition = zeros(4, 3);
footVelocity = zeros(4, 3);
contactNormalForce = zeros(4, 1);
contactTangentForce = zeros(4, 3);
wallContactForce = zeros(4, 3);
actuatorTorque = zeros(4, 4);
actuatorSaturation = zeros(4, 4);
actuatorPower = zeros(4, 4);
for leg = 1:4
    base = 22 + (leg - 1) * 40;
    footPosition(leg, :) = simToRobotVector3D(v(base+7:base+9)).';
    footVelocity(leg, :) = simToRobotVector3D(v(base+10:base+12)).';
    lowerN = simToRobotVector3D(v(base+13:base+15));
    stepN = simToRobotVector3D(v(base+16:base+18));
    lowerF = simToRobotVector3D(v(base+19:base+21));
    stepF = simToRobotVector3D(v(base+22:base+24));
    contactNormalForce(leg) = max(0, lowerN(3) + stepN(3));
    contactTangentForce(leg, :) = (lowerF + stepF).';
    wallContactForce(leg, :) = stepN.';
    actuatorTorque(leg, :) = v(base+28:base+31).';
    lim = max(abs(v(base+32:base+35)), 1e-9);
    actuatorSaturation(leg, :) = (v(base+28:base+31) ./ lim).';
    actuatorPower(leg, :) = v(base+36:base+39).';
end

z = [pos; quat; vel; omegaBody; footPosition(:); footVelocity(:); contactNormalForce; ...
    contactTangentForce(:); wallContactForce(:); actuatorTorque(:); actuatorSaturation(:); actuatorPower(:)];
end
