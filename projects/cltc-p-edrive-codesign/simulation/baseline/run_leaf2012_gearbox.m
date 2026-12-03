function [trace,summary,verification] = run_leaf2012_gearbox(gear,motorCase,folder,model)
% Run the lossy, two-stage LEAF model in closed loop, without motor regeneration.
% Optional case inputs override the model workspace only for this simulation.
% An empty folder evaluates the nominal pass for temperature boundary iteration.
root = traction_runtime();
if nargin<4, model = 'traction_leaf2012_gear_thermal'; end
file = fullfile(root,[model '.slx']);
if ~isfile(file) && strcmp(model,'traction_leaf2012_gear_thermal'), build_leaf_gearbox_model(); end
load_system(file);
assert(strcmpi(get_param(model,'FileName'),file),'A different model copy is open.');
ws = get_param(model,'ModelWorkspace');
if nargin==0
    gear = getVariable(ws,'gear');
    motorCase = getVariable(ws,'gearMotorCase');
    folder = fullfile(root,'results','LEAF2012','CLTC-P_gearbox');
    boundarySource = 'Previously solved EM61 housing, 1 s interpolation, prescribed one-way';
else
    assert(nargin>=3 && size(motorCase,2)==2 && all(isfinite(motorCase),'all'));
    boundarySource = 'EM61 housing for the specified cycle and thermal conditions, prescribed one-way';
end
assert(motorCase(1,1)==0 && motorCase(end,1)==1800 && all(diff(motorCase(:,1))>0));
verification = checkLimits(gear);
verification.meshMap = getVariable(ws,'gearMapCheck');
assert(verification.meshMap.maxRelativeQuadratureError<0.015 && ...
    verification.meshMap.maxSampledInterpolationError<0.10,'Review contact sampling and lookup resolution.');
trace = simulate(model,0.02,gear,motorCase); summary = energySummary(trace);
t = trace.time_s; generated = trace.gear_loss_W;
verification.sampleCount = height(trace);
verification.maxMechanicalPowerResidual_W = max(abs(trace.motor_shaft_W-trace.wheel_W-generated));
verification.maxTorqueIterationResidual_Nm = max(trace.torque_iteration_Nm);
verification.lookupOutsideSamples = nnz(trace.outside_map);
verification.maxBearingSpeed_mm_rpm = max(trace.bearing_speed_factor);
verification.motorRegeneration_Wh = trapz(t,max(0,-trace.motor_shaft_W))/3600;
verification.storedHeat_Wh = (trace{end,nodeNames()}-trace{1,nodeNames()})*gear.capacity/3600;
verification.airOut_Wh = trapz(t,trace.case_to_air_W)/3600;
verification.motorCaseOut_Wh = trapz(t,trace.case_to_motor_W)/3600;
verification.heatBalanceResidual_Wh = summary.total_loss_Wh(1)-verification.airOut_Wh ...
    -verification.motorCaseOut_Wh-verification.storedHeat_Wh;
verification.maxSpeedError_kph = max(abs(trace.speed_kph-trace.target_kph));
assert(all(isfinite(trace{:,:}),'all') && all(trace{:,lossNames()}>=-1e-10,'all'));
assert(verification.maxMechanicalPowerResidual_W<1e-5 && verification.maxTorqueIterationResidual_Nm<1e-5);
assert(verification.lookupOutsideSamples==0 && verification.maxBearingSpeed_mm_rpm<5e5);
assert(verification.motorRegeneration_Wh<1e-8 && min(trace.motor_torque_Nm)>-1e-8);
assert(abs(verification.heatBalanceResidual_Wh)<0.01);
assert(max(abs(trace{1,nodeNames()}'-gear.initial_C))<1e-9);
assert(max(abs(trace.motor_case_boundary_C-interp1(motorCase(:,1),motorCase(:,2),t)))<1e-7);
if strlength(string(folder))==0, return; end
fine = simulate(model,0.01,gear,motorCase);
verification.halfStepMaxNodeDifference_C = max(abs(trace{:,nodeNames()}-fine{1:2:end,nodeNames()}),[],'all');
verification.halfStepLossDifference_Wh = trapz(fine.time_s,fine.gear_loss_W)/3600-summary.total_loss_Wh(1);
assert(verification.halfStepMaxNodeDifference_C<0.05 && abs(verification.halfStepLossDifference_Wh)<0.15);
ideal = readtable(fullfile(root,'results','LEAF2012','CLTC-P_mechanical_summary.csv'));
verification.archivedIdealShaft_kWh = ideal.shaft_kWh(1);
verification.motorShaftChangeVsArchive_Wh = 1000*(summary.motor_shaft_kWh(1)-ideal.shaft_kWh(1));
verification.matlabRelease = version('-release');
verification.oilLevel_m = gear.oilLevel;
verification.initial_C = gear.initial_C';
verification.ambient_C = gear.ambient_C;
verification.boundarySource = boundarySource;
if ~isfolder(folder), mkdir(folder); end
seconds = trace(1:50:end,:); seconds.time_s = round(seconds.time_s);
assert(isequal(seconds.time_s,(0:1800)'));
writetable(seconds,fullfile(folder,'CLTC-P_gearbox_1s.csv'));
writetable(summary,fullfile(folder,'CLTC-P_gearbox_summary.csv'));
names = string(lossNames())'; power = trace{:,lossNames()};
[peaks,loc] = max(power,[],1);
component = table(names,trapz(t,power)'/3600,peaks',t(loc),'VariableNames', ...
    {'component','loss_Wh','peak_W','peak_time_s'});
writetable(component,fullfile(folder,'component_energy.csv'));
temperatures = trace{:,nodeNames()}; [peaks,loc] = max(temperatures,[],1);
node = table(string(nodeNames())',gear.capacity,temperatures(1,:)',peaks',t(loc),temperatures(end,:)', ...
    'VariableNames',{'node','capacity_J_per_K','initial_C','peak_C','peak_time_s','final_C'});
writetable(node,fullfile(folder,'node_temperatures.csv'));
writelines(jsonencode(verification,PrettyPrint=true),fullfile(folder,'verification.json'));
save(fullfile(folder,'CLTC-P_gearbox.mat'),'trace','summary','verification','gear','-v7');
plotCycle(trace,summary,folder);
export_gearbox_network(gear,folder);
print(['-s' model '/Vehicle/Two-stage reducer'],'-dpng','-r160',fullfile(folder,'减速器子系统.png'));
% Static oil surface is not measured. Perturb it at fixed thermal oil mass
% to isolate the geometrical uncertainty in immersion and bearing oil drag.
level_m = gear.oilLevel+[-0.010;0;0.010];
levelStudy = table(level_m);
for j=1:3
    if j==2
        row=summary(1,:);
    else
        perturbed = gear; perturbed.oilLevel=level_m(j);
        trial = simulate(model,0.02,perturbed,motorCase);
        phaseSummary = energySummary(trial); row=phaseSummary(1,:);
        assert(all(trial.outside_map==0) && max(trial.bearing_speed_factor)<5e5);
    end
    levelStudy.mesh_Wh(j)=row.mesh1_Wh+row.mesh2_Wh; levelStudy.bearing_Wh(j)=row.bearing_Wh;
    levelStudy.churning_Wh(j)=row.churning_Wh; levelStudy.total_loss_Wh(j)=row.total_loss_Wh;
    levelStudy.peak_sump_C(j)=row.peak_sump_C;
end
writetable(levelStudy,fullfile(folder,'oil_level_sensitivity.csv'));
disp(summary); disp(verification);
end

function check = checkLimits(p)
[vis,~] = gearbox_viscosity([40;100],p);
assert(max(abs(vis-[p.nu40;p.nu100]))<1e-10);
T = p.initial_C; [wheel,~,loss,heat] = gearbox_losses(70,0,T,p);
assert(abs(wheel-70*prod(p.ratio))<1e-8 && ~any(loss) && ~any(heat));
[rate,boundary] = gearbox_thermal_rate(heat,repmat(p.ambient_C,11,1),0,p.ambient_C,p);
assert(~any(rate) && ~any(boundary));
testDrive = [50 400;0 400;-20 300;-40 -200;60 2]; imbalance = 0;
for k = 1:size(testDrive,1)
    Nm = testDrive(k,1); rpm = testDrive(k,2);
    [out,~,loss,heat,parts] = gearbox_losses(Nm,rpm,T,p);
    err = (Nm*prod(p.ratio)-out)*rpm*pi/30-sum(loss);
    imbalance = max(imbalance,abs(err));
    assert(abs(sum(heat)-sum(loss))<1e-9 && abs(sum(parts)-sum(loss(3:8)))<1e-9 && all(loss>=0));
    if Nm==0, assert(out*rpm<0 && sum(loss)>0); end
end
assert(imbalance<1e-7);
[~,~,cold] = gearbox_losses(50,400,repmat(25,11,1),p);
[~,~,warm] = gearbox_losses(50,400,repmat(75,11,1),p);
check = struct('pointPowerResidual_W',imbalance,'point25C_loss_W',sum(cold),'point75C_loss_W',sum(warm));
assert(abs(sum(cold-warm))>1);
p.lossScale = 0;
[out,~,loss,heat] = gearbox_losses(50,400,T,p);
assert(abs(out-50*prod(p.ratio))<1e-8 && ~any(loss) && ~any(heat));
end

function tr = simulate(model,step,gearOverride,motorCase)
input = Simulink.SimulationInput(model);
input=setVariable(input,'gear',gearOverride,'Workspace',model);
input=setVariable(input,'gearMotorCase',motorCase,'Workspace',model);
input = setModelParameter(input,'FixedStep',num2str(step,16),'StopTime','1800');
result = sim(input); logs = result.logsout;
v = logs.get('speed_ms').Values; t = v.Time;
assert(numel(t)==round(1800/step)+1 && abs(t(1))+abs(t(end)-1800)<1e-8);
name = {'speed_ref_kph','rpm','torque_Nm','wheel_rpm','wheel_drive_torque_Nm','gear_mid_torque_Nm','brake_command_Nm','gear_motor_case_C'};
tr = table(t,v.Data(:)*3.6,'VariableNames',{'time_s','speed_kph'});
fields = {'target_kph','motor_rpm','motor_torque_Nm','wheel_rpm','wheel_torque_Nm','mid_torque_Nm','brake_command_Nm','motor_case_boundary_C'};
for j=1:numel(fields), tr.(fields{j}) = samples(logs,name{j},t); end
groups = {'gear_loss_W','gear_nodes_C','bearing_parts_W','gear_boundary_W','gear_diagnostics'};
labels = {lossNames(),nodeNames(),{'bearing_roll_W','bearing_slide_W','bearing_drag_W','bearing_seal_W'}, ...
    {'case_to_air_W','case_to_motor_W'},{'torque_iteration_Nm','outside_map','bearing_speed_factor'}};
for j=1:numel(groups), tr = [tr array2table(samples(logs,groups{j},t),'VariableNames',labels{j})]; end %#ok<AGROW>
tr.motor_shaft_W = tr.motor_rpm.*tr.motor_torque_Nm*pi/30;
tr.wheel_W = tr.wheel_rpm.*tr.wheel_torque_Nm*pi/30;
tr.gear_loss_W = sum(tr{:,lossNames()},2);
end

function values = samples(logs,label,t)
ts = logs.get(label).Values; data = ts.Data;
if ~ts.IsTimeFirst, data = permute(data,[ndims(data),1:ndims(data)-1]); end
data = reshape(data,numel(ts.Time),[]);
if isequal(ts.Time,t), values = data; return; end
[u,idx] = unique(ts.Time,'last');
values = interp1(u,data(idx,:),t,'linear');
end

function names = nodeNames()
names = {'input_C','intermediate_C','output_C','bearing1_C','bearing2_C','bearing3_C', ...
    'bearing4_C','bearing5_C','bearing6_C','sump_C','case_C'};
end

function names = lossNames()
names = {'mesh1_W','mesh2_W','bearing1_W','bearing2_W','bearing3_W','bearing4_W','bearing5_W', ...
    'bearing6_W','churn_pinion1_W','churn_gear1_W','churn_pinion2_W','churn_gear2_W'};
end

function out = energySummary(tr)
edges = [0 1800;0 674;674 1367;1367 1800]; phase = ["full";"low";"medium";"high"];
out = table(phase);
for j = 1:4
    q = tr(tr.time_s>=edges(j,1)-1e-8 & tr.time_s<=edges(j,2)+1e-8,:);
    t = q.time_s; E = trapz(t,q{:,lossNames()},1)/3600;
    out.distance_km(j) = trapz(t,q.speed_kph)/3600;
    out.motor_shaft_kWh(j) = trapz(t,q.motor_shaft_W)/3.6e6;
    out.net_wheel_kWh(j) = trapz(t,q.wheel_W)/3.6e6;
    out.wheel_backdrive_Wh(j) = trapz(t,max(0,-q.wheel_W))/3600;
    out.mesh1_Wh(j)=E(1); out.mesh2_Wh(j)=E(2); out.bearing_Wh(j)=sum(E(3:8));
    out.churning_Wh(j)=sum(E(9:12)); out.total_loss_Wh(j)=sum(E);
    [out.peak_loss_W(j),i]=max(q.gear_loss_W); out.peak_loss_s(j)=t(i);
    [out.peak_sump_C(j),i]=max(q.sump_C); out.peak_sump_s(j)=t(i);
    out.end_sump_C(j)=q.sump_C(end); out.end_case_C(j)=q.case_C(end);
end
end

function plotCycle(tr,s,folder)
fig = figure('Visible','off','Color','w','Position',[120 90 1130 920]); cleanup=onCleanup(@() close(fig));
tiles=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(tiles,'2012 款 LEAF 两级减速器 · CLTC-P 有损传动仿真');
t=tr.time_s; use=1:10:height(tr); tplot=t(use);
ax=nexttile; plot(ax,tplot,tr.speed_kph(use),'Color',[.16 .34 .50]); ylabel(ax,'车速（km/h）');
yyaxis(ax,'right'); plot(ax,tplot,tr.motor_torque_Nm(use),'Color',[.72 .31 .16]); ylabel(ax,'电机轴转矩（N·m）');
grid(ax,'on'); title(ax,'整车闭环产生的速度与负载');
ax=nexttile; P=[tr.mesh1_W,tr.mesh2_W,sum(tr{:,{'bearing1_W','bearing2_W','bearing3_W','bearing4_W','bearing5_W','bearing6_W'}},2), ...
    sum(tr{:,{'churn_pinion1_W','churn_gear1_W','churn_pinion2_W','churn_gear2_W'}},2)];
area(ax,tplot,P(use,:)/1000,'LineStyle','none'); colororder(ax,[.20 .42 .62;.36 .65 .72;.87 .54 .27;.72 .32 .32]);
legend(ax,{'一级啮合','二级啮合','六个轴承','齿轮搅油'},'Location','northwest','NumColumns',4);
ylabel(ax,'损耗功率（kW）'); title(ax,sprintf('分项功率 · 全程机械损耗 %.2f Wh',s.total_loss_Wh(1))); grid(ax,'on');
ax=nexttile; plot(ax,tplot,tr{use,{'input_C','intermediate_C','output_C','sump_C','case_C','motor_case_boundary_C'}},'LineWidth',1.3);
legend(ax,{'输入轴组件','中间轴组件','输出轴组件','油池','箱体','电机壳体边界'},'Location','northwest','NumColumns',3);
ylabel(ax,'温度（°C）'); xlabel(ax,'循环时间（s）'); title(ax,'齿轮轴组件、油池与箱体的温度响应'); grid(ax,'on');
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,'CLTC-P_减速器损耗与温度.png'),'Resolution',170);
end
