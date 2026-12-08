function xNext = slPlantStepVector(in)
%SLPLANTSTEPVECTOR Vector-input wrapper for the frame plant discrete step.

x = in(1:20);
u = in(21:26);
p = tachikomaFrameParams();
xNext = framePlantStep(x, u, 0.0005, p);
end
