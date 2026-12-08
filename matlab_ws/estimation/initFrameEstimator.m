function est = initFrameEstimator(p)
%INITFRAMEESTIMATOR Initialize the sensor-only planar state estimator.

est = struct();
est.x = 0.0;
est.z = p.legNom;
est.theta = 0.0;
est.vx = 0.0;
est.vz = 0.0;
est.omega = 0.0;

est.biasA = zeros(2, 1);
est.biasG = 0.0;
est.calibTime = 0.0;
est.calibrated = false;

est.len = [p.legNom; p.legNom];
est.ang = zeros(2, 1);
est.lenRate = zeros(2, 1);
est.angRate = zeros(2, 1);
est.relX = zeros(2, 1);
est.relVX = zeros(2, 1);

est.contact = [true; true];
est.contactOnTime = zeros(2, 1);
est.contactOffTime = zeros(2, 1);
est.airTime = 0.0;
est.stepDist = inf;
est.stepHeight = 0.0;
est.stepX = NaN;
est.stepConfidence = 0;
est.stepKnown = false;

est.meanLen = p.legNom;
est.meanLenRate = 0.0;
est.bothContacts = true;
est.anyContact = true;
est.zResidual = 0.0;
est.thetaResidual = 0.0;
end
