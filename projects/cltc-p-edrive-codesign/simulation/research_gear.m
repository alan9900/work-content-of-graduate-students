function g = research_gear(c,x)
% Precompute total and component drag, referred to motor shaft [Nm].
% Evaluate the copied contact/bearing/churning equations on a uniform lubricant
% temperature grid. Retain the full 11-node network for transient heat transport.
cfg = c.base;
r = cfg.vehicle.reducer;
r.drivenTeeth(1) = x(3);
r.normalModule_mm = r.normalModule_mm*x(4);
r.faceWidth_mm = r.faceWidth_mm*x(4);
r.transverseModule_mm = r.normalModule_mm./cosd(r.helixAngle_deg);
r.drivingPitchDiameter_mm = r.transverseModule_mm.*r.drivingTeeth;
r.supportSpacing_mm = r.supportSpacing_mm*x(4);
r.intermediateShaftSpans_mm = r.intermediateShaftSpans_mm*x(4);
r.oilFill_L = r.oilFill_L*x(4)^3;
r.drivenPitchDiameter_mm = r.transverseModule_mm.*r.drivenTeeth;
cfg.vehicle.reducer = r;
p = leaf_gearbox_parameters(cfg);
p.span([1 3]) = p.span([1 3])*x(4);
p.position([1 4]) = p.position([1 4])*x(4);
p.oilLevel = p.oilLevel*x(4);
p.radialClearance = p.radialClearance*x(4);
p.axialClearance = p.axialClearance*x(4);
p.capacity(end) = c.reducerCase_kg*x(4)^2*900;
p.GcaseAir = p.GcaseAir*x(4)^2;
p.GoilCase = p.GoilCase*x(4)^2;
p.GgearOilStill = p.GgearOilStill*x(4)^2;
p.GgearOilSplash = p.GgearOilSplash*x(4)^2;
p.ambient_C = c.boundary_C;
root = fileparts(mfilename('fullpath'));
files = {'research_gear','build_gearbox_mesh_maps','gearbox_mesh_contact','gearbox_losses','gearbox_viscosity'};
signature = cellfun(@(f)fileread(which(f)),files,'UniformOutput',false);
file = fullfile(root,'_work',sprintf('gear_z%d_s%.4f.mat',x(3),x(4)));
if isfield(c,'catalogGearID')
    file = fullfile(root,'_work',sprintf('nsga2_catalog_%03d.mat',c.catalogGearID));
end
if isfile(file)
    saved = load(file);
    if isequaln(saved.inputs,p) && isequal(saved.signature,signature)
        g = saved.g;
        return
    end
end
inputs = p;
p = build_gearbox_mesh_maps(p);
torque = [0 2 8 20 40 70 110 170 240];
rpm = [0 2 12 50 120 260 450 650 860 1050 1250];
temperature = [15 25 40 60 80 100];
values = zeros(numel(torque),numel(rpm),numel(temperature),15);
for k = 1:numel(temperature)
    T = repmat(temperature(k),11,1);
    for j = 2:numel(rpm)
        w = rpm(j)*prod(p.ratio)*pi/30;
        for i = 1:numel(torque)
            [~,~,loss,heat] = gearbox_losses(torque(i),rpm(j),T,p);
            values(i,j,k,:) = [loss(1:2);sum(loss(3:8));sum(loss(9:12));heat]/w;
        end
    end
end
g.p = p;
g.drag = griddedInterpolant({torque,rpm,temperature},values,'linear','none');
save(file,'g','inputs','signature');
end
