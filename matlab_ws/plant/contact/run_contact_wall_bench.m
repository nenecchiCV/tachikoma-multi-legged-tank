function out = run_contact_wall_bench(initialSpeed, mass, tEnd)
%RUN_CONTACT_WALL_BENCH Integrate horizontal impact against a vertical riser.
if nargin < 1, initialSpeed = 0.7; end
if nargin < 2, mass = 0.08; end
if nargin < 3, tEnd = 0.35; end
c = tachikomaContactParams();
dt = 1e-5;
n = round(tEnd / dt);
x = -0.12; vx = initialSpeed;
logX = zeros(1,n); logF = zeros(1,n); logT=(0:n-1)*dt;
tic
for k=1:n
    penetration = x + c.wheelRadius;
    f = 0;
    if penetration > 0
        f = c.wallStiffness * penetration + c.wallDamping * max(vx,0);
    end
    ax = -f / mass;
    vx = vx + ax * dt;
    x = x + vx * dt;
    logX(k)=x; logF(k)=f;
end
elapsed=toc;
out=struct('time',logT,'x',logX,'wallForce',logF,'peakWallForce',max(logF), ...
    'realTimeRatio',tEnd/elapsed,'finalVelocity',vx);
end
