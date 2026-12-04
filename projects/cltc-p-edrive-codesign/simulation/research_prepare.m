function a = research_prepare(c,x)
% Assemble one design; every design uses the same wheel-end task.
root = fileparts(mfilename('fullpath'));
base = fullfile(root,'baseline');
a.c = c; a.x = x;
a.g = research_gear(c,x);
a.v = c.base.vehicle;
a.ratio = prod(a.g.p.ratio);
a.lengthRatio = x(1)/160;
a.fluxRatio = (x(2)/1)^(-c.gapSensitivity);
a.torqueScale = a.lengthRatio*a.fluxRatio;
a.motorMass = c.motorFixed_kg + c.motorActive_kg*a.lengthRatio;
p = a.g.p;
a.gearMass = sum(p.shaftMass) + sum(p.capacity(4:9))/p.steelCp + ...
    p.oilLitres*.001*p.rho20 + p.capacity(end)/900;
wave = readmatrix(fullfile(root,'inputs','EM61_3000rpm_torque.csv'));
a.refMean = trapz(wave(:,1),wave(:,3))/range(wave(:,1));
a.refRipple = 100*range(wave(:,3))/a.refMean;
a.meanTorque = a.refMean*a.torqueScale;
a.ripple = a.refRipple*x(2)^(-c.rippleGapExponent);
a.score = 1/(c.scoreWeights*[a.refMean/a.meanTorque;a.ripple/a.refRipple]);
e = load(fullfile(base,'MotorCAD_EM61_step4_temperature','EM61_温度维查表.mat'));
% Opt-in only. The archived map and all default entry points remain unchanged.
a.mapLengthRatio = a.lengthRatio;
a.mapFluxRatio = a.fluxRatio;
a.mapTorqueScale = a.torqueScale;
if isfield(c,'motorTemperatureMapFile') && strlength(string(c.motorTemperatureMapFile))>0
    e = load(c.motorTemperatureMapFile,'lut','raw','metadata');
    assert(strcmp(e.metadata.schema,'em61_temperature_map_v1'),'Expected a packed EM61 map.');
    exact = isfield(c,'motorTemperatureMapExact') && c.motorTemperatureMapExact;
    geom = [160,1];
    if exact, geom = reshape(x(1:2),1,[]); end
    assert(max(abs([e.metadata.stack_mm,e.metadata.gap_mm]-geom))<1e-8, ...
        'EM61 map dimensions do not match the selected lookup geometry.');
    if exact
        % This file already represents the candidate. Do not scale its losses twice.
        a.mapLengthRatio = 1;
        a.mapFluxRatio = 1;
        a.mapTorqueScale = 1;
    end
end
l = e.lut;
values = cat(4,l.copper_W,l.statorYoke_W,l.statorTooth_W,l.rotorYoke_W, ...
    l.rotorPole_W,l.magnet_W,l.current_Arms,l.lineVoltage_Vpeak,double(e.raw.labElectricalValid));
a.motorMap = griddedInterpolant({l.torque_Nm,l.rpm,l.temperature_degC},values,'linear','none');
a.maxTorque = griddedInterpolant({l.rpm,l.temperature_degC},l.maxTorque_Nm,'linear','none');
a.e = e.metadata;
data = load(fullfile(base,'MotorCAD_EM61_step3_thermal','EM61_3615rpm_热网络.mat'));
s = data.em61_thermal.steady;
L = s.L_W_per_K*a.lengthRatio^c.thermalAreaExponent;
fixed = isfinite(s.fixedTemperature_C(:));
dynamic = ~fixed & s.C_J_per_K(:)>0;
alg = ~fixed & ~dynamic;
R = zeros(numel(dynamic),nnz(dynamic));   % reconstruct all rises above common boundary
R(dynamic,:) = eye(nnz(dynamic));
R(alg,:) = -(L(alg,alg)\L(alg,dynamic));
a.K = L(dynamic,:)*R;
assert(norm(a.K-a.K',inf)<1e-7);
a.K = (a.K+a.K')/2;
a.capacity = s.C_J_per_K(dynamic)*a.lengthRatio;
a.massStep = diag(a.capacity/c.h);
a.heatSolve = decomposition(a.massStep+a.K,'chol');
a.source = zeros(nnz(dynamic),6);
ids = s.nodeId(dynamic);
groups = {[335 341 350 358 364 373],9,[351 374],15,62,13};
for k = 1:6
    [ok,idx] = ismember(groups{k},ids);
    assert(all(ok));
    heat = s.nodeHeat_W(dynamic);
    a.source(idx,k) = heat(idx)/sum(heat(idx));
end
a.hot = R(startsWith(string(s.nodeName(:)),["EWdg","Wdg_","Winding","SlotCentre"]),:);
a.pm = find(ids==13); a.case = find(ids==1);
a.n = nnz(dynamic);
a.initial = repmat(c.initial_C,a.n+11,1);
cycle = readmatrix(fullfile(base,'data','cltc-p.csv'));
time = (0:c.h:cycle(end,1))';
assert(time(end)==cycle(end,1) && all(diff(cycle(:,1))>0));
v = interp1(cycle(:,1),cycle(:,2),time)/3.6;
a.t = time(1:end-1);
a.duty = [(v(1:end-1)+v(2:end))/2,diff(v)/c.h];
end
