function out = run_contact_drop_bench(dropHeight, mass, tEnd)
%RUN_CONTACT_DROP_BENCH Integrate the single-wheel vertical drop benchmark.
if nargin < 1, dropHeight = 0.12; end
if nargin < 2, mass = 0.08; end
if nargin < 3, tEnd = 0.8; end
c = tachikomaContactParams();
dt = 1e-5;
n = round(tEnd / dt);
z = dropHeight + c.wheelRadius;
vz = 0.0;
g = 9.81;
logZ = zeros(1, n); logN = zeros(1, n); logT = (0:n-1)*dt;
tic
for k = 1:n
    [fn, ~, ~] = wheelContactForce(z, vz, 0, 0, c);
    az = fn / mass - g;
    vz = vz + az * dt;
    z = z + vz * dt;
    logZ(k) = z; logN(k) = fn;
end
elapsed = toc;
idx = round(n/2):n;
out = struct('time', logT, 'z', logZ, 'normalForce', logN, ...
    'finalZ', mean(logZ(idx)), 'staticPenetration', mass*g/c.groundStiffness, ...
    'peakNormalForce', max(logN), 'realTimeRatio', tEnd/elapsed, ...
    'oscillationStd', std(logZ(idx) - mean(logZ(idx))));
end
