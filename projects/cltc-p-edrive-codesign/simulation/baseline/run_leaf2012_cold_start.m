function [comparison,verification] = run_leaf2012_cold_start()
% CLTC-P cold start of both assemblies, with matched EM61 shaft duty and casing temperature.
root = traction_runtime();
source = 'traction_leaf2012_gear_thermal';
if ~isfile(fullfile(root,[source '.slx'])), build_leaf_gearbox_model(); end
load_system(fullfile(root,[source '.slx']));
assert(strcmpi(get_param(source,'FileName'),fullfile(root,[source '.slx'])));
ws = get_param(source,'ModelWorkspace'); nominalGear = getVariable(ws,'gear');
oldCase = getVariable(ws,'gearMotorCase');
folder = fullfile(root,'results','LEAF2012','CLTC-P_cold25');
if ~isfolder(folder), mkdir(folder); end

% Re-evaluate the 65 C reference on the lossy motor shaft under exactly the same coupling.
[warm,~,~,hotCheck] = matchedCase(65,nominalGear,oldCase,source,'');
[cold,g,m,coldCheck] = matchedCase(25,nominalGear,[0 25;1800 25],source,folder);
comparison = [warm;cold];
verification = struct('matlabRelease',version('-release'),'warm',hotCheck,'cold',coldCheck, ...
    'housing_heat_boundary','one-way from calculated EM61 casing to gearbox; shaft load is recomputed', ...
    'motor_network','Motor-CAD conductance and capacity export at 3615 rpm, 65 C and 6.5 L/min', ...
    'coolant_flow_L_min',6.5);
writetable(comparison,fullfile(folder,'25C_vs_65C.csv'));
writelines(jsonencode(verification,PrettyPrint=true),fullfile(folder,'coupling_verification.json'));
keep = 1:50:height(g);
combined = [g(keep,{'time_s','speed_kph','motor_rpm','motor_torque_Nm','motor_shaft_W','wheel_W','gear_loss_W', ...
    'input_C','intermediate_C','output_C','sump_C','case_C','motor_case_boundary_C'}) ...
    m(keep,{'motor_input_W','motor_loss_W','copper_loss_W','stator_iron_loss_W','rotor_iron_loss_W','magnet_loss_W', ...
    'winding_hotspot_C','magnet_C','housing_C','coolant_outlet_C'})];
combined.bearing_peak_C = max(g{keep,{'bearing1_C','bearing2_C','bearing3_C','bearing4_C','bearing5_C','bearing6_C'}},[],2);
writetable(combined,fullfile(folder,'CLTC-P_cold25_1s.csv'));
plot_leaf2012_cltcp_results(fullfile(folder,'motor'));
plotCold(combined,folder);
disp(comparison);
end

function [row,g,m,checks] = matchedCase(T,gear,boundary,source,folder)
gear.initial_C(:) = T; gear.ambient_C = T;
model = source;
maxMismatch = Inf; tolerance = 2e-4;
for pass=1:6
    fprintf('CLTC-P %.0f C, interface pass %d\n',T,pass);
    [g,gs,gv] = run_leaf2012_gearbox(gear,boundary,'',model);
    [m,ms,mv] = run_leaf2012_cltcp_electrothermal(T,shaftDuty(g,model),'');
    maxMismatch = max(abs(m.housing_C-g.motor_case_boundary_C));
    fprintf('EM61 casing max difference %.8g C\n',maxMismatch);
    boundary = [m.time_s m.housing_C];
    if maxMismatch<tolerance, break; end
end
assert(maxMismatch<tolerance,'The motor casing and gearbox boundary did not converge.');
if ~isempty(folder)
    model = saveColdModel(source,gear,boundary,T);
    [g,gs,gv] = run_leaf2012_gearbox(gear,boundary,fullfile(folder,'gearbox'),model);
    [m,ms,mv] = run_leaf2012_cltcp_electrothermal(T,shaftDuty(g,model),fullfile(folder,'motor'));
    maxMismatch = max(abs(m.housing_C-g.motor_case_boundary_C));
    assert(maxMismatch<tolerance,'Exported motor and reducer traces use different casing conditions.');
end
assert(isequal(m.time_s,g.time_s) && max(abs(m.shaft_power_W-g.motor_shaft_W))<1e-8);
assert(max(abs([m.winding_hotspot_C(1),m.magnet_C(1),m.housing_C(1),m.coolant_outlet_C(1), ...
    g.sump_C(1),g.case_C(1),g.motor_case_boundary_C(1)]-T))<1e-8);
assert(mv.ambient_C==T && mv.coolantInlet_C==T && mv.coolantFlow_L_min==6.5);
t = g.time_s; integralWh = @(x) trapz(t,x)/3600;
motorWh = integralWh(m.motor_loss_W);
gearWh = gs.total_loss_Wh(1);
closureWh = integralWh(m.motor_input_W-g.wheel_W)-motorWh-gearWh;
assert(abs(closureWh)<1e-7 && gv.motorRegeneration_Wh<1e-8);
bearing = max(g{:,{'bearing1_C','bearing2_C','bearing3_C','bearing4_C','bearing5_C','bearing6_C'}},[],2);
[bearingPeak,ib] = max(bearing); [windingPeak,iw] = max(m.winding_hotspot_C); [magnetPeak,im] = max(m.magnet_C);
row = table(T,mv.ambient_C,mv.coolantInlet_C,gs.distance_km(1),gs.motor_shaft_kWh(1), ...
    gs.net_wheel_kWh(1),ms.motor_input_kWh(1),motorWh,integralWh(m.copper_loss_W), ...
    integralWh(m.stator_iron_loss_W),integralWh(m.rotor_iron_loss_W),integralWh(m.magnet_loss_W), ...
    gs.mesh1_Wh(1),gs.mesh2_Wh(1),gs.bearing_Wh(1),gs.churning_Wh(1),gearWh,motorWh+gearWh, ...
    windingPeak,t(iw),magnetPeak,t(im),max(m.housing_C),max(m.coolant_outlet_C), ...
    gs.peak_sump_C(1),gs.peak_sump_s(1),gs.end_sump_C(1),max(g.case_C),bearingPeak,t(ib), ...
    'VariableNames',{'initial_C','ambient_C','coolant_inlet_C','distance_km','motor_shaft_kWh','net_wheel_kWh', ...
    'motor_electrical_input_kWh','motor_loss_Wh','motor_copper_Wh','stator_iron_Wh','rotor_iron_Wh', ...
    'magnet_loss_Wh','mesh1_Wh','mesh2_Wh','bearings_Wh','churning_Wh','gearbox_loss_Wh','combined_loss_Wh', ...
    'winding_peak_C','winding_peak_s','magnet_peak_C','magnet_peak_s','motor_case_peak_C','coolant_outlet_peak_C', ...
    'sump_peak_C','sump_peak_s','sump_end_C','gear_case_peak_C','bearing_peak_C','bearing_peak_s'});
checks = struct('temperature_C',T,'model',[model '.slx'],'samples',height(g),'interfacePasses',pass, ...
    'maxCasingMismatch_C',maxMismatch,'zeroTimeMotorAndGear_C',T,'noRegen_Wh',gv.motorRegeneration_Wh, ...
    'maxSpeedError_kph',gv.maxSpeedError_kph,'electromechanicalBalanceResidual_Wh',closureWh, ...
    'motorThermalBalanceResidual_J',mv.thermalClosure.residual_J,'gearThermalBalanceResidual_Wh',gv.heatBalanceResidual_Wh);
end

function d = shaftDuty(g,model)
d = g(:,{'time_s','target_kph','speed_kph','motor_rpm','motor_torque_Nm','motor_shaft_W'});
d.Properties.VariableNames{'target_kph'} = 'speed_ref_kph';
d.Properties.VariableNames{'motor_shaft_W'} = 'shaft_power_W';
d.Properties.UserData = [model '.slx'];
end

function model = saveColdModel(source,gear,boundary,T)
root = fileparts(mfilename('fullpath')); model = 'traction_leaf2012_cold25';
file = fullfile(root,[model '.slx']); created = ~isfile(file);
if created
    assert(~bdIsLoaded(model),'Another model with the cold-start name is open.');
    copyfile(fullfile(root,[source '.slx']),file);
end
load_system(file);
assert(strcmpi(get_param(model,'FileName'),file) && strcmp(get_param(model,'Dirty'),'off'), ...
    'Another copy or an edited cold-start model is open.');
try
    ws = get_param(model,'ModelWorkspace');
    assignin(ws,'gear',gear); assignin(ws,'gearMotorCase',boundary);
    cfg = getVariable(ws,'cfg'); cfg.cooling.inlet_degC = T;
    cfg.simulation.initialMotor_degC=T; cfg.simulation.ambient_degC=T;
    assignin(ws,'cfg',cfg);
    save_system(model,file);
catch issue
    close_system(model,0);
    if created && isfile(file), delete(file); end
    rethrow(issue);
end
end

function plotCold(d,folder)
f=figure('Visible','off','Color','w','Position',[100 70 1050 790]);
cleanup=onCleanup(@()close(f));
layout=tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
title(layout,'2012 款 LEAF · CLTC-P 25 °C 冷启动');
minutes=d.time_s/60; ax=nexttile;
plot(ax,minutes,d{:,{'winding_hotspot_C','magnet_C','housing_C','coolant_outlet_C'}},'LineWidth',1.4);
ylabel(ax,'温度（°C）'); legend(ax,{'绕组热点','永磁体','电机壳体','冷却液出口'},'Location','northwest','NumColumns',2);
title(ax,'电机温度'); grid(ax,'on');
ax=nexttile; plot(ax,minutes,d{:,{'bearing_peak_C','intermediate_C','sump_C','case_C'}},'LineWidth',1.4);
ylabel(ax,'温度（°C）'); legend(ax,{'轴承最高温度','中间轴组件','油池','减速器箱体'},'Location','northwest','NumColumns',2);
title(ax,'减速器温度'); grid(ax,'on');
ax=nexttile; plot(ax,minutes,d{:,{'motor_loss_W','gear_loss_W'}}/1000,'LineWidth',0.9);
ylabel(ax,'损耗功率（kW）'); xlabel(ax,'循环时间（min）'); legend(ax,{'电机电磁损耗','减速器机械损耗'},'Location','northwest');
title(ax,'同一轴端工况下的损耗'); grid(ax,'on');
set(findall(f,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(f,fullfile(folder,'25度冷启动_电机与减速器.png'),'Resolution',170);
end
