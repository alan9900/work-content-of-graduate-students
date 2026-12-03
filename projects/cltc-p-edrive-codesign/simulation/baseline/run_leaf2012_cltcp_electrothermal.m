function [trace, summary, verification] = run_leaf2012_cltcp_electrothermal(common_C,drive,folder)
% Run the LEAF SV CLTC-P motor thermal analysis using the native EM61 network.
% With inputs, prescribe uniform initial/ambient/inlet temperature and measured
% shaft duty. An empty folder evaluates one pass without exporting/refining.
root = fileparts(mfilename('fullpath'));
assert(~ispc || ~startsWith(root,'C:','IgnoreCase',true),'Use a non-C-drive project.');
thermalFile = fullfile(root,'MotorCAD_EM61_step3_thermal','EM61_3615rpm_热网络.mat');
lookupFile = fullfile(root,'MotorCAD_EM61_step4_temperature','EM61_温度维查表.mat');
thermalInput = load(thermalFile,'em61_thermal');
electrical = load(lookupFile,'lut','raw','metadata');
thermal = thermalInput.em61_thermal;
net = thermalNetwork(thermal.steady);
assert(net.base_C == thermal.ambient_C && net.base_C == thermal.coolantInlet_C);
assert(net.base_C == electrical.metadata.windingReference_degC);
validation = verifyFixedLossStep(net,thermal);
if nargin==0
    common_C = net.base_C;
    [drive,mechanicalSummary] = run_traction_cycle("CLTC-P",1,-1,"traction_leaf2012");
    folder = fullfile(root,'results','LEAF2012','CLTC-P_electrothermal');
    mechanicalModel = "traction_leaf2012.slx";
else
    assert(nargin==3 && isscalar(common_C) && isfinite(common_C));
    mechanicalModel = string(drive.Properties.UserData);
    mechanicalSummary = table(trapz(drive.time_s,drive.speed_kph)/3600, ...
        trapz(drive.time_s,drive.shaft_power_W)/3.6e6,'VariableNames',{'distance_km','shaft_kWh'});
end
% Equal prescribed boundaries give zero constant forcing in relative coordinates.
% Keep the Motor-CAD export's winding resistance reference separate from that origin.
net.base_C = common_C;
net.windingReference_C = electrical.metadata.windingReference_degC;
fprintf('HEAT CHECK: %d states, %d algebraic nodes, %.5f C steady, %.5f C transient\n', ...
    nnz(net.dynamic),nnz(net.algebraic),validation.maxSteadyNodeError_C,validation.maxStepError_C);

t = drive.time_s;
h = median(diff(t));
assert(numel(t) == 90001 && t(1) == 0 && t(end) == 1800 && abs(h-.02) < 1e-10);
n = drive.motor_rpm;
tau = drive.motor_torque_Nm;
shaft = tau .* n * (pi/30);
assert(max(abs(shaft-drive.shaft_power_W)) < 1e-7,'Inconsistent mechanical power.');
assert(all(n >= 0 & tau >= 0) && all(isfinite(tau)));
fprintf('MECHANICAL CHECK: %d solver samples, %.3f km, %.6f kWh shaft\n', ...
    numel(t),mechanicalSummary.distance_km,mechanicalSummary.shaft_kWh);

solution = solveCycle(net,electrical,t,n,tau);
trace = [drive solution.signals];
summary = summarizePhases(trace);
assert(abs(summary.shaft_energy_kWh(1) - mechanicalSummary.shaft_kWh) < 1e-8);
assert(abs(sum(summary.motor_input_kWh(2:4)) - summary.motor_input_kWh(1)) < 1e-9);
assert(abs(sum(summary.distance_km(2:4)) - summary.distance_km(1)) < 1e-9);

verification = validation;
verification.initialNodeTemperature_C = common_C;
verification.ambient_C = common_C;
verification.coolantInlet_C = common_C;
verification.coolantFlow_L_min = thermal.coolantFlow_L_min;
verification.thermalMatrixReference_C = thermal.ambient_C;
verification.windingResistanceReference_C = net.windingReference_C;
verification.thermalClosure = solution.closure;
assert(max(abs(solution.temperature_C(1,:)-common_C))<1e-10);
assert(max(abs(solution.temperature_C(:,net.fixed)-common_C),[],'all')<1e-10);
if strlength(string(folder))==0, return; end
% Repeat the integration with half the thermal step and the same mechanical inputs.
fineTime = linspace(0,t(end),2*numel(t)-1)';
fineDrive = interp1(t,[n tau],fineTime,'linear');
fine = solveCycle(net,electrical,fineTime,fineDrive(:,1),fineDrive(:,2));
delta_C = max(abs(fine.temperature_C(1:2:end,:)-solution.temperature_C),[],'all');
fineLoss_Wh = trapz(fineTime,fine.signals.motor_loss_W)/3600;
coarseLoss_Wh = trapz(t,trace.motor_loss_W)/3600;
assert(delta_C < .01 && abs(fineLoss_Wh-coarseLoss_Wh) < .05,'Thermal step check failed.');

verification.thermalInput = "MotorCAD_EM61_step3_thermal/EM61_3615rpm_热网络.mat";
verification.electricalInput = "MotorCAD_EM61_step4_temperature/EM61_温度维查表.mat";
verification.mechanicalModel = mechanicalModel;
verification.matlabRelease = version('-release');
verification.fixedThermalNetworkRPM = thermal.shaftSpeed_rpm;
verification.sampleCount = numel(t);
verification.integrationStep_s = h;
verification.refinedIntegrationStep_s = h/2;
verification.refinementMaxNodeDifference_C = delta_C;
verification.refinementLossDifference_Wh = fineLoss_Wh-coarseLoss_Wh;
verification.refinedThermalClosure = fine.closure;
verification.minimumTorqueMargin_Nm = min(trace.thermal_torque_margin_Nm);
verification.torqueLimitedSamples = nnz(trace.thermal_torque_margin_Nm < -1e-7);
verification.windingHeatNodeIds = net.nodeId(net.winding);
verification.fixedNodeIds = net.nodeId(net.fixed);
verification.minimumLookupTemperature_C = min(trace.magnet_C);
verification.maximumLookupTemperature_C = max(trace.magnet_C);

if ~isfolder(folder)
    mkdir(folder);
end
keep = abs(t-round(t)) < 1e-8;
seconds = trace(keep,:);
seconds.time_s = round(seconds.time_s);
assert(isequal(seconds.time_s,(0:1800)'));
peaks = temperaturePeaks(trace);
nodeTemperature_C = solution.temperature_C;
nodeId = net.nodeId;
nodeName = thermal.steady.nodeName;
steadyAndStep = table(verification.stepChannels(:),verification.stepErrorByChannel_C(:), ...
    'VariableNames',{'channel','max_abs_error_C'});
writetable(seconds,fullfile(folder,'CLTC-P_electrothermal_1s.csv'));
writetable(summary,fullfile(folder,'CLTC-P_electrothermal_summary.csv'));
writetable(peaks,fullfile(folder,'CLTC-P_temperature_peaks.csv'));
writetable(steadyAndStep,fullfile(folder,'MotorCAD_step_validation.csv'));
writelines(jsonencode(verification,PrettyPrint=true),fullfile(folder,'CLTC-P_verification.json'));
save(fullfile(folder,'CLTC-P_electrothermal.mat'),'trace','summary','peaks','verification', ...
    'mechanicalSummary','nodeTemperature_C','nodeId','nodeName','-v7');
disp(summary(:,{'phase','distance_km','shaft_energy_kWh','motor_input_kWh','motor_energy_eff_pct'}));
disp(peaks);
fprintf('PASS: %.4g J heat residual, %.5g C refinement, %.6f Wh loss refinement\n', ...
    solution.closure.residual_J,delta_C,fineLoss_Wh-coarseLoss_Wh);
end

function net = thermalNetwork(s)
L = s.L_W_per_K;
C = s.C_J_per_K(:);
nodeId = s.nodeId(:);
fixed = isfinite(s.fixedTemperature_C(:));
dynamic = ~fixed & C > 0;
algebraic = ~fixed & C == 0;
assert(numel(C) == 66 && nnz(fixed) == 2 && nnz(dynamic) == 35 && nnz(algebraic) == 29);
assert(all(C >= 0) && norm(L-L.',inf) < 1e-8 && norm(sum(L,2),inf) < 1e-8);
fixedTemps = s.fixedTemperature_C(fixed);
assert(all(fixedTemps == fixedTemps(1)));
idx = @(id) nodesById(nodeId,id);
zFromX = -(L(algebraic,algebraic)\L(algebraic,dynamic));
K = L(dynamic,dynamic) + L(dynamic,algebraic)*zFromX;
assert(norm(K-K.',inf) < 1e-8);
K = (K+K.')/2;
heatGroups = {[335 341 350 358 364 373], 9, [351 374], 15, 62, 13};
sourceMap = zeros(numel(C),numel(heatGroups));
for k = 1:numel(heatGroups)
    rows = idx(heatGroups{k});
    weight = s.nodeHeat_W(rows);
    assert(all(weight > 0) && all(dynamic(rows)));
    sourceMap(rows,k) = weight/sum(weight);
end
assert(isequal(any(sourceMap>0,2),s.nodeHeat_W(:)>0));
winding = idx(heatGroups{1});
dynamicNumber = cumsum(dynamic);
names = string(s.nodeName(:));
hotspot = startsWith(names,["EWdg","Wdg_","Winding","SlotCentre"]);
net = struct('nodeId',nodeId,'L',L,'C',C,'capacity',C(dynamic),'K',K, ...
    'dynamic',dynamic,'algebraic',algebraic,'fixed',fixed,'base_C',fixedTemps(1), ...
    'zFromX',zFromX,'sourceMap',sourceMap(dynamic,:),'fixedPower',s.nodeHeat_W(:), ...
    'winding',winding,'windingState',dynamicNumber(winding), ...
    'windingCapacityShare',C(winding)/sum(C(winding)), ...
    'hotspot',hotspot,'magnetState',dynamicNumber(idx(13)), ...
    'magnet',idx(13),'rotorYoke',idx(15),'statorYoke',idx(9),'housing',idx(1), ...
    'outlet',idx(29),'ambientBoundary',idx(0),'inletBoundary',idx(132));
end

function position = nodesById(ids,wanted)
[found,position] = ismember(wanted(:),ids);
assert(all(found),'Missing Motor-CAD thermal node.');
end

function validation = verifyFixedLossStep(net,thermal)
rise = net.K\net.fixedPower(net.dynamic);
scale = sqrt(net.capacity);
[modes,rates] = eig(net.K./(scale*scale.'),'vector');
assert(all(rates>0),'The reduced thermal network is unstable.');
steady_C = reconstruct(net,rise.');
steadyError = max(abs(steady_C.'-thermal.steady.temperature_C(:)));
t = thermal.step.time_s(:);
initialMode = (scale.*rise).'*modes;
X = rise.' - ((exp(-t*rates.').*initialMode)*modes.')./scale.';
temperatures = reconstruct(net,X);
channels = temperatureSignals(net,temperatures);
names = channels.Properties.VariableNames;
errors = zeros(1,numel(names));
for j = 1:numel(names)
    errors(j) = max(abs(channels.(names{j})-thermal.step.(names{j})(:)));
end
assert(steadyError < .015 && max(errors) < .25,'Motor-CAD thermal validation failed.');
validation = struct('thermalNodes',numel(net.C),'dynamicStates',nnz(net.dynamic), ...
    'algebraicNodes',nnz(net.algebraic),'fixedTemperatureNodes',nnz(net.fixed), ...
    'fastestTimeConstant_s',1/max(rates),'slowestTimeConstant_s',1/min(rates), ...
    'maxSteadyNodeError_C',steadyError,'maxStepError_C',max(errors), ...
    'stepChannels',{names},'stepErrorByChannel_C',errors);
end

function result = solveCycle(net,electrical,t,n,tau)
lut = electrical.lut;
breakpoints = lut.temperature_degC(:);
assert(isequal(breakpoints,[25;65;100]));
axes = {lut.torque_Nm,lut.rpm,breakpoints};
temperatureGrid = repmat(breakpoints.',numel(t),1);
speedGrid = repmat(n,1,numel(breakpoints));
torqueGrid = repmat(tau,1,numel(breakpoints));
valid = griddedInterpolant(axes,double(electrical.raw.labElectricalValid),'linear','none');
assert(all(valid(torqueGrid,speedGrid,temperatureGrid) >= 1-1e-12,'all'), ...
    'The mechanical cycle uses unsolved electrical lookup cells.');
fields = {'copper_W','statorYoke_W','statorTooth_W','rotorYoke_W','rotorPole_W', ...
    'magnet_W','current_Arms'};
refValues = zeros(numel(fields),numel(breakpoints),numel(t));
for k = 1:numel(fields)
    interpolation = griddedInterpolant(axes,lut.(fields{k}),'linear','none');
    refValues(k,:,:) = reshape(interpolation(torqueGrid,speedGrid,temperatureGrid).', ...
        1,numel(breakpoints),numel(t));
end
assert(all(isfinite(refValues) & refValues >= 0,'all'));

h = median(diff(t));
assert(max(abs(diff(t)-h)) < 1e-8);
mass = diag(net.capacity);
implicit = decomposition(mass + .5*h*net.K,'chol');
transition = implicit\(mass - .5*h*net.K);
inputGain = implicit\(.5*h*eye(size(mass)));
alpha = electrical.metadata.copperTemperatureCoefficient_per_K;
refR = 1 + alpha*(electrical.metadata.windingReference_degC-20);
copperSlope = alpha/refR;
theta = zeros(size(mass,1),1);
history = zeros(numel(t),numel(theta));
operating = zeros(numel(t),numel(fields));
[lastPower,values] = operatingPoint(net,refValues(:,:,1),breakpoints,copperSlope,theta);
operating(1,:) = values.';
for k = 2:numel(t)
    bias = transition*theta + inputGain*lastPower;
    power = operatingPoint(net,refValues(:,:,k),breakpoints,copperSlope,theta);
    next = bias + inputGain*power;
    for iteration = 1:8
        [power,values] = operatingPoint(net,refValues(:,:,k),breakpoints,copperSlope,next);
        updated = bias + inputGain*power;
        change = max(abs(updated-next));
        if change < 1e-10
            break
        end
        next = updated;
    end
    assert(change < 1e-10,'Thermal corrector failed to converge.');
    theta = updated;
    lastPower = power;
    history(k,:) = theta.';
    operating(k,:) = values.';
end

T = reconstruct(net,history);
signals = temperatureSignals(net,T);
signals = [signals array2table(operating,'VariableNames', ...
    {'copper_loss_W','stator_yoke_loss_W','stator_tooth_loss_W','rotor_yoke_loss_W', ...
    'rotor_pole_loss_W','magnet_loss_W','phase_current_Arms'})];
signals.stator_iron_loss_W = sum(operating(:,2:3),2);
signals.rotor_iron_loss_W = sum(operating(:,4:5),2);
signals.motor_loss_W = sum(operating(:,1:6),2);
signals.motor_input_W = tau.*n*(pi/30) + signals.motor_loss_W;
signals.motor_eff_pct = 100*(tau.*n*(pi/30))./max(signals.motor_input_W,eps);
limit = griddedInterpolant({lut.rpm,breakpoints},lut.maxTorque_Nm,'linear','none');
assert(all(signals.magnet_C>=breakpoints(1)-1e-9 & signals.magnet_C<=breakpoints(end)+1e-9));
lookupMagnet_C = min(max(signals.magnet_C,breakpoints(1)),breakpoints(end));
signals.thermal_torque_margin_Nm = limit(n,lookupMagnet_C)-tau;
assert(all(isfinite(signals.thermal_torque_margin_Nm) & signals.thermal_torque_margin_Nm >= -1e-7), ...
    'The new torque limit would invalidate the prescribed mechanical cycle.');
signals.ambient_heat_W = -(T-net.base_C)*net.L(net.ambientBoundary,:).';
signals.coolant_heat_W = -(T-net.base_C)*net.L(net.inletBoundary,:).';
signals.stored_heat_J = (T-net.base_C)*net.C;
input = trapz(t,signals.motor_loss_W);
ambient = trapz(t,signals.ambient_heat_W);
coolant = trapz(t,signals.coolant_heat_W);
stored = signals.stored_heat_J(end)-signals.stored_heat_J(1);
residual = input-ambient-coolant-stored;
assert(abs(residual) < 1 && all(isfinite(T),'all'),'Cycle thermal balance check failed.');
result = struct('temperature_C',T,'signals',signals,'closure', ...
    struct('generated_J',input,'coolant_J',coolant,'ambient_J',ambient,'stored_J',stored, ...
    'residual_J',residual));
end

function [power,values] = operatingPoint(net,reference,breakpoints,copperSlope,theta)
magnet_C = net.base_C + theta(net.magnetState);
assert(magnet_C >= breakpoints(1)-1e-9 && magnet_C <= breakpoints(end)+1e-9,'PM temperature exceeds the map.');
magnet_C = min(max(magnet_C,breakpoints(1)),breakpoints(end));
k = 1 + (magnet_C > breakpoints(2));
f = (magnet_C-breakpoints(k))/(breakpoints(k+1)-breakpoints(k));
values = reference(:,k) + f*(reference(:,k+1)-reference(:,k));
power = net.sourceMap*values(1:6);
oldCopper = net.sourceMap(net.windingState,1)*values(1);
localCopper = oldCopper.*(1+copperSlope*(theta(net.windingState)+(net.base_C-net.windingReference_C)));
power(net.windingState) = localCopper;
values(1) = sum(localCopper);
end

function T = reconstruct(net,history)
T = repmat(net.base_C,size(history,1),numel(net.C));
T(:,net.dynamic) = net.base_C + history;
T(:,net.algebraic) = net.base_C + history*net.zFromX.';
end

function signals = temperatureSignals(net,T)
signals = table(max(T(:,net.hotspot),[],2),T(:,net.winding)*net.windingCapacityShare, ...
    T(:,net.magnet),T(:,net.rotorYoke),T(:,net.statorYoke),T(:,net.housing),T(:,net.outlet), ...
    'VariableNames',{'winding_hotspot_C','winding_average_C','magnet_C','rotor_yoke_C', ...
    'stator_yoke_C','housing_C','coolant_outlet_C'});
end

function peaks = temperaturePeaks(trace)
fields = ["winding_hotspot_C";"winding_average_C";"magnet_C";"rotor_yoke_C"; ...
    "stator_yoke_C";"housing_C";"coolant_outlet_C"];
V = trace{:,cellstr(fields)};
[maximum,idx] = max(V,[],1);
peaks = table(fields,V(1,:).',maximum.',trace.time_s(idx),V(end,:).', ...
    'VariableNames',{'component','start_C','peak_C','peak_time_s','end_C'});
end

function summary = summarizePhases(trace)
t = trace.time_s;
phase = ["Total";"Low";"Medium";"High"];
start = [0;0;674;1367];
finish = [1800;674;1367;1800];
stats = zeros(numel(phase),13);
for k = 1:numel(phase)
    mask = t >= start(k)-1e-8 & t <= finish(k)+1e-8;
    s = trace(mask,:);
    energy = trapz(s.time_s,s{:,[ ...
        "shaft_power_W","copper_loss_W","stator_iron_loss_W","rotor_iron_loss_W", ...
        "magnet_loss_W","motor_input_W"]})/3.6e6;
    distance = trapz(s.time_s,s.speed_kph)/3600;
    stats(k,:) = [distance,energy,100*energy(6)/distance,100*energy(1)/energy(6), ...
        max(s.phase_current_Arms),max(s.winding_hotspot_C),max(s.magnet_C),max(s.motor_loss_W)];
end
summary = [table(phase,start,finish,'VariableNames',{'phase','start_s','end_s'}), ...
    array2table(stats,'VariableNames',{'distance_km','shaft_energy_kWh','copper_loss_kWh', ...
    'stator_iron_loss_kWh','rotor_iron_loss_kWh','magnet_loss_kWh','motor_input_kWh', ...
    'motor_input_kWh_per_100km','motor_energy_eff_pct','peak_phase_Arms', ...
    'winding_hotspot_peak_C','magnet_peak_C','peak_motor_loss_W'})];
end
