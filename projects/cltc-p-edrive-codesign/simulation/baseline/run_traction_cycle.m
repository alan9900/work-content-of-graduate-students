function [results,summary] = run_traction_cycle(cycle,repeats,fixedTemp,model)
%RUN_TRACTION_CYCLE Run the LEAF SV mechanical model or an electrothermal case.
% With no arguments, run one CLTC-P in the 2012 LEAF SV configuration.
% A fixed LUT temperature (argument 3) requires a calibrated thermal model.
% Argument 4 can select a historical paper model explicitly.
arguments
    cycle (1,1) string {mustBeMember(cycle,["UDDS","HWFET","CLTC-P"])} = "CLTC-P"
    repeats (1,1) double {mustBeInteger,mustBePositive} = 1
    fixedTemp (1,1) double {mustBeFinite} = -1
    model (1,1) string {mustBeMember(model,["traction_leaf2012","traction_electrothermal","traction_electrothermal_two_stage"])} = ...
        "traction_leaf2012"
end
root = traction_runtime();
model = char(model);
if ~isfile(fullfile(root,[model '.slx']))
    switch model
        case 'traction_leaf2012'
            build_traction_model();
        case 'traction_electrothermal_two_stage'
            build_two_stage_traction_model();
        otherwise
            build_traction_model(traction_parameters());
    end
end
if ~bdIsLoaded(model)
    load_system(fullfile(root,[model '.slx']));
end
ws = get_param(model,'ModelWorkspace');
cfg = getVariable(ws,'cfg');
mechanicalOnly = isfield(cfg.simulation,'mechanicalOnly') && cfg.simulation.mechanicalOnly;
drive = traction_cycle_data(cycle,repeats);
twoStage = isfield(cfg.vehicle,'reducer');
if mechanicalOnly
    assert(fixedTemp == -1,'traction:NoLeafThermalCalibration', ...
        'A fixed LUT temperature requires a calibrated LEAF electrothermal model.');
else
    lut = getVariable(ws,'lut');
    assert(fixedTemp == -1 || (fixedTemp >= lut.temperature_degC(1) && ...
        fixedTemp <= lut.temperature_degC(end)), 'Fixed temperature is outside the calibrated LUT range.');
    if twoStage
        reducer = cfg.vehicle.reducer;
        gearRatio = prod(reducer.drivenTeeth(:)./reducer.drivingTeeth(:));
    else
        gearRatio = cfg.vehicle.gearRatio;
    end
    maxRefRPM = max(drive(:,2))/3.6 * gearRatio * 60/(2*pi*cfg.vehicle.wheelRadius_m);
    assert(maxRefRPM <= max(lut.rpm),'The drive cycle exceeds the speed range of the motor LUT.');
end
input = Simulink.SimulationInput(model);
input = setVariable(input,'drive',drive,'Workspace',model);
input = setVariable(input,'lookupFixed_degC',fixedTemp,'Workspace',model);
input = setModelParameter(input,'StopTime',num2str(drive(end,1)));
out = sim(input);
logs = out.logsout;

speed = logs.get('speed_ms').Values;
t = speed.Time;
v = speed.Data(:)*3.6;
vRef = sample(logs,'speed_ref_kph',t);
rpm = sample(logs,'rpm',t);
torque = sample(logs,'torque_Nm',t);
request = sample(logs,'torque_request_Nm',t);
tqLimit = sample(logs,'torque_limit_Nm',t);
brake = sample(logs,'brake_command_Nm',t);
if mechanicalOnly
    shaft = sample(logs,'shaft_power_W',t);
    results = table(t,vRef,v,v-vRef,rpm,request,torque,tqLimit,brake,shaft,'VariableNames', ...
        {'time_s','speed_ref_kph','speed_kph','speed_error_kph','motor_rpm','torque_request_Nm', ...
        'motor_torque_Nm','torque_limit_Nm','brake_command_Nm','shaft_power_W'});
else
    shaft = torque .* rpm .* (2*pi/60);
    losses = sample(logs,'losses_W',t);
    Tpm = sample(logs,'PM_degC',t,'previous');
    Tslot = sample(logs,'slot_degC',t,'previous');
    lookupT = sample(logs,'lookup_degC',t,'previous');
    eff = sample(logs,'efficiency_pct',t);
    amps = sample(logs,'current_Arms',t);
    mech = cfg.motor.mechanicalRef_W .* (abs(rpm)./cfg.motor.mechanicalRef_rpm).^cfg.motor.mechanicalExponent;
    results = table(t,vRef,v,v-vRef,rpm,request,torque,tqLimit,brake,amps,losses(:,1), ...
        losses(:,2),losses(:,3),mech,shaft,eff,Tpm,Tslot,lookupT,'VariableNames', ...
        {'time_s','speed_ref_kph','speed_kph','speed_error_kph','motor_rpm','torque_request_Nm', ...
        'motor_torque_Nm','torque_limit_Nm','brake_command_Nm','phase_current_Arms', ...
        'copper_loss_W','stator_iron_loss_W','rotor_iron_loss_W','mechanical_loss_W', ...
        'shaft_power_W','lookup_efficiency_pct','PM_degC','slot_degC','lookup_degC'});
end
if twoStage
    results.gear_mid_torque_Nm = sample(logs,'gear_mid_torque_Nm',t);
    results.gear_mid_rpm = sample(logs,'gear_mid_rpm',t);
    results.wheel_drive_torque_Nm = sample(logs,'wheel_drive_torque_Nm',t);
    results.wheel_rpm = sample(logs,'wheel_rpm',t);
end

duration = drive(end,1)/repeats;
summary = table();
for k = 1:repeats
    i = t >= (k-1)*duration-1e-8 & t <= k*duration+1e-8;
    tk = t(i);
    err = v(i)-vRef(i);
    saturated = request(i) > tqLimit(i)+0.1;
    if mechanicalOnly
        row = table(cycle,k,duration,trapz(tk,vRef(i))/3600,trapz(tk,v(i))/3600, ...
            max(abs(err)),sqrt(trapz(tk,err.^2)/duration),trapz(tk,saturated), ...
            max(rpm(i)),max(torque(i)),max(shaft(i))/1e3,trapz(tk,shaft(i))/3.6e6, ...
            'VariableNames',{'cycle','repeat','duration_s','ref_distance_km','distance_km', ...
            'max_error_kph','rms_error_kph','torque_clipping_s','peak_motor_rpm', ...
            'peak_motor_torque_Nm','peak_shaft_kW','shaft_kWh'});
        summary = [summary;row]; %#ok<AGROW>
        continue
    end
    powerIn = shaft(i) + sum(losses(i,:),2) + mech(i);
    motoring = shaft(i) > 1;
    etaMean = trapz(tk,eff(i))/duration;
    etaMotoring = trapz(tk,eff(i).*motoring)/max(eps,trapz(tk,motoring));
    etaEnergy = 100*trapz(tk,shaft(i))/max(eps,trapz(tk,powerIn));
    values = {cycle,k,fixedTemp,duration,max(abs(err)),sqrt(trapz(tk,err.^2)/duration), ...
        trapz(tk,saturated),max(Tpm(i)),Tpm(find(i,1,'last')),max(Tslot(i)),max(amps(i)), ...
        etaMean,etaMotoring,etaEnergy,trapz(tk,shaft(i))/3.6e6,trapz(tk,powerIn)/3.6e6};
    summary = [summary;cell2table(values,'VariableNames', ...
        {'cycle','repeat','fixed_lookup_degC','duration_s','max_error_kph','rms_error_kph', ...
        'torque_clipping_s','peak_PM_degC','end_PM_degC','peak_slot_degC','peak_phase_Arms', ...
        'time_avg_eff_pct','motoring_avg_eff_pct','energy_eff_pct','shaft_kWh','input_kWh'})]; %#ok<AGROW>
end
end

function value = sample(logs,name,t,method)
if nargin < 4
    method = 'linear';
end
ts = logs.get(name).Values;
n = numel(ts.Time);
if ts.IsTimeFirst
    data = reshape(ts.Data,n,[]);
else
    order = [ndims(ts.Data),1:(ndims(ts.Data)-1)];
    data = reshape(permute(ts.Data,order),n,[]);
end
if isequal(ts.Time,t)
    value = data;
else
    [times,i] = unique(ts.Time,'last');
    assert(numel(times) >= 2,'Signal %s did not log the full simulation.',name);
    value = interp1(times,data(i,:),t,method,'extrap');
end
end
