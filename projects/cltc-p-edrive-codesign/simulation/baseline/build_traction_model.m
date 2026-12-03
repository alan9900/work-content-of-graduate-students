function model = build_traction_model(cfg,lut)
%BUILD_TRACTION_MODEL Build the LEAF SV by default, or a supplied configuration.
if nargin < 1
    cfg = leaf2012_parameters();
end
isLeaf = isfield(cfg,'modelName') && strcmp(cfg.modelName,'traction_leaf2012');
mechanicalOnly = isLeaf && (nargin < 2 || isempty(lut));
if mechanicalOnly
    lut = [];
else
    if nargin < 2
        lut = build_traction_luts(cfg);
    end
    checkTables(lut);
    if isLeaf
        assert(isfield(cfg,'thermal') && all(isfield(cfg.motor, ...
            {'mechanicalRef_W','mechanicalRef_rpm','mechanicalExponent'})), ...
            'LEAF electrothermal operation requires matching thermal and mechanical-loss parameters.');
    end
    assert(cfg.thermal.step_s >= cfg.simulation.step_s && ...
        abs(cfg.thermal.step_s/cfg.simulation.step_s - round(cfg.thermal.step_s/cfg.simulation.step_s)) < 1e-8, ...
        'The thermal step must be a positive multiple of the solver step.');
end
root = traction_runtime();
model = 'traction_electrothermal';
twoStage = isfield(cfg.vehicle,'reducer');
if twoStage
    validateattributes(cfg.vehicle.reducer.drivingTeeth,{'numeric'}, ...
        {'vector','numel',2,'integer','positive','finite','real'});
    validateattributes(cfg.vehicle.reducer.drivenTeeth,{'numeric'}, ...
        {'vector','numel',2,'integer','positive','finite','real'});
    model = 'traction_electrothermal_two_stage';
end
cycle = "UDDS";
peakTorque = 'cfg.motor.peakTorque25_Nm';
if isLeaf
    assert(twoStage,'The LEAF needs its two-stage reducer.');
    model = cfg.modelName;
    cycle = "CLTC-P";
    peakTorque = 'cfg.motor.peakTorque_Nm';
    cfg.simulation.mechanicalOnly = mechanicalOnly;
end
file = fullfile(root,[model '.slx']);
load_system('simulink');
if bdIsLoaded(model)
    assert(strcmp(get_param(model,'Dirty'),'off'),'Save edits in the open model before rebuilding.');
elseif isfile(file)
    load_system(file);
else
    new_system(model,'Model');
end
Simulink.BlockDiagram.deleteContents(model);
ws = get_param(model,'ModelWorkspace');
drive = traction_cycle_data(cycle,1);
assignin(ws,'cfg',cfg);
assignin(ws,'lut',lut);
assignin(ws,'drive',drive);
assignin(ws,'lookupFixed_degC',-1);
set_param(model,'SolverType','Fixed-step','Solver','ode4','FixedStep', ...
    num2str(cfg.simulation.step_s,16),'StopTime',num2str(drive(end,1)), ...
    'SignalLogging','on','SignalLoggingName','logsout','SaveTime','off','SaveOutput','off', ...
    'ReturnWorkspaceOutputs','on','AlgebraicLoopMsg','error');

block(model,'Sources/From Workspace','DvCycle',[30 125 140 160], ...
    'VariableName','drive','Interpolate','on','OutputAfterFinalValue','Holding final value');
driver = subsystem(model,'Driver',[236 109 370 183]);
motor = subsystem(model,'Motor',[490 91 655 364]);
vehicle = subsystem(model,'Vehicle',[778 36 912 97]);
measurements = subsystem(model,'Motor measurements',[778 124 935 364]);
buildDriver(driver,peakTorque);
buildVehicle(vehicle,twoStage);
if mechanicalOnly
    buildLeafMechanicalMotor(motor);
    telemetry = {'torque_Nm','rpm','torque_limit_Nm','shaft_power_W'};
    for k = 1:numel(telemetry)
        y = 25+55*k;
        inport(measurements,telemetry{k},k,[25 y 57 y+15]);
        scope = ['Scope ' strrep(telemetry{k},'_',' ')];
        block(measurements,'Sinks/Scope',scope,[185 y-6 230 y+23]);
        wire(measurements,[telemetry{k} '/1'],[scope '/1']);
    end
    firstMeasurement = 1;
else
    buildMotor(motor,root,twoStage);
    buildMeasurements(measurements);
    telemetry = {'torque_Nm','losses_W','PM_degC','slot_degC','efficiency_pct', ...
        'rpm','current_Arms','torque_limit_Nm','lookup_degC'};
    firstMeasurement = 2;
end
set_param(driver,'BackgroundColor','[0.85, 0.93, 1]');
set_param(motor,'BackgroundColor','[1, 0.95, 0.82]');
set_param(vehicle,'BackgroundColor','[0.86, 0.95, 0.88]');
wire(model,'DvCycle/1','Driver/1');
wire(model,'Driver/1','Motor/1');
wire(model,'Driver/2','Vehicle/2');
wire(model,'Motor/1','Vehicle/1');
goto(model,'Speed',[960 55 1050 78]);
wire(model,'Vehicle/1','Speed source/1');
from(model,'Speed','Driver speed',[104 209 193 232]);
wire(model,'Driver speed/1','Driver/2');
if twoStage
    goto(model,'MotorRPM',[960 92 1050 115]);
    wire(model,'Vehicle/2','MotorRPM source/1');
    from(model,'MotorRPM','Motor speed',[389 218 468 241]);
else
    from(model,'Speed','Motor speed',[366 214 453 237]);
end
wire(model,'Motor speed/1','Motor/2');
logSignal(model,'DvCycle',1,'speed_ref_kph');
logSignal(model,'Vehicle',1,'speed_ms');
logSignal(model,'Driver',1,'torque_request_Nm');
logSignal(model,'Driver',2,'brake_command_Nm');
for k = firstMeasurement:numel(telemetry)
    wire(model,sprintf('Motor/%d',k),sprintf('Motor measurements/%d',k-firstMeasurement+1));
end
for k = 1:numel(telemetry)
    logSignal(model,'Motor',k,telemetry{k});
end

block(model,'Sinks/Scope','Vehicle speed and reference',[211 28 267 67],'NumInputPorts','2');
block(model,'Math Operations/Gain','Vehicle kmh',[108 268 170 299],'Gain','3.6');
from(model,'Speed','Scope speed',[12 272 93 294]);
wire(model,'Scope speed/1','Vehicle kmh/1');
wire(model,'DvCycle/1','Vehicle speed and reference/1');
goto(model,'DisplaySpeed',[190 274 275 297]);
wire(model,'Vehicle kmh/1','DisplaySpeed source/1');
from(model,'DisplaySpeed','Measured kmh',[83 39 155 59]);
wire(model,'Measured kmh/1','Vehicle speed and reference/2');
if isLeaf
    annotation(model,'2012 Nissan LEAF SV  |  EM61 + RE1F61A',[447 24 760 52]);
elseif twoStage
    annotation(model,'Two-stage reducer  |  Reference motor and chassis',[448 24 780 52]);
else
    annotation(model,'1-D traction system  |  Fig. 3',[480 26 761 55]);
end
if mechanicalOnly
    annotation(model,'CLTC-P  |  Speed in km/h\nShaft torque and power at the EM61 nameplate limits',[24 355 438 406]);
else
    annotation(model,'DvCycle: km/h   |   Vehicle feedback: m/s\nMotor: torque / rpm / PM temperature LUTs',[24 355 414 406]);
end

set_param(model,'SimulationCommand','update');
save_system(model,file);
end

function buildMeasurements(sys)
names = {'Losses_W','T_PM_degC','T_slot_degC','Efficiency_pct','rpm_motor', ...
    'Current_Arms','Tq_max_Nm','T_lookup_degC'};
for k = 1:numel(names)
    y = 35+42*(k-1);
    inport(sys,names{k},k,[32 y 64 y+15]);
end
block(sys,'Sinks/Scope','Copper and iron losses',[263 26 314 56]);
block(sys,'Sinks/Scope','PM and slot temperatures',[263 68 314 139],'NumInputPorts','3');
block(sys,'Sinks/Scope','Efficiency percent',[263 151 314 181]);
block(sys,'Sinks/Scope','Speed current and torque limit',[263 197 314 307],'NumInputPorts','3');
scopes = {'Copper and iron losses/1','PM and slot temperatures/1', ...
    'PM and slot temperatures/2','Efficiency percent/1', ...
    'Speed current and torque limit/1','Speed current and torque limit/2', ...
    'Speed current and torque limit/3','PM and slot temperatures/3'};
for k = 1:numel(names)
    wire(sys,[names{k} '/1'],scopes{k});
end
end

function buildDriver(sys,peakTorque)
inport(sys,'speed_ref_kph',1,[21 36 51 50]);
inport(sys,'Speed_ms',2,[21 111 51 125]);
block(sys,'Math Operations/Gain','kmh to ms',[100 28 151 57],'Gain','1/3.6');
block(sys,'Math Operations/Sum','Speed error',[199 32 219 58],'Inputs','+-');
block(sys,'Math Operations/Gain','Overspeed',[244 126 289 153],'Gain','-1');
block(sys,'Math Operations/Bias','Brake deadband',[323 126 383 153],'Bias','-cfg.driver.brakeDeadband_ms');
pid(sys,'PID APS',[289 28 388 62],'accelPID',[peakTorque '/cfg.driver.accelGain_Nm'], ...
    'cfg.driver.accelIntegralLimit');
pid(sys,'PID BPS',[425 124 524 161],'brakePID','cfg.driver.brakeLimit_Nm/cfg.driver.brakeGain_Nm', ...
    'cfg.driver.brakeIntegralLimit');
block(sys,'Math Operations/Gain','APS to Nm',[424 29 489 61],'Gain','cfg.driver.accelGain_Nm');
block(sys,'Math Operations/Gain','BPS to Nm',[554 125 619 160],'Gain','cfg.driver.brakeGain_Nm');
block(sys,'Sources/Constant','Zero',[489 2 519 22],'Value','0');
block(sys,'Logic and Bit Operations/Relational Operator','Stopped reference',[191 203 229 237],'Operator','<=');
block(sys,'Logic and Bit Operations/Relational Operator','Release brake',[349 203 390 237],'Operator','<=');
block(sys,'Signal Routing/Switch','Brake priority',[646 29 692 73], ...
    'Criteria','u2 > Threshold','Threshold','0');
block(sys,'Signal Routing/Switch','Idle at stop',[713 45 750 91], ...
    'Criteria','u2 > Threshold','Threshold','0');
outport(sys,'Tq_mot_Nm',1,[813 60 845 75]);
outport(sys,'BPS_Nm',2,[813 138 845 153]);
wire(sys,'speed_ref_kph/1','kmh to ms/1');
wire(sys,'kmh to ms/1','Speed error/1');
wire(sys,'Speed_ms/1','Speed error/2');
wire(sys,'Speed error/1','PID APS/1');
wire(sys,'Speed error/1','Overspeed/1');
wire(sys,'Overspeed/1','Brake deadband/1');
wire(sys,'Brake deadband/1','PID BPS/1');
wire(sys,'speed_ref_kph/1','Stopped reference/1');
wire(sys,'Zero/1','Stopped reference/2');
wire(sys,'Stopped reference/1','PID APS/2');
wire(sys,'Brake deadband/1','Release brake/1');
wire(sys,'Zero/1','Release brake/2');
wire(sys,'Release brake/1','PID BPS/2');
wire(sys,'PID APS/1','APS to Nm/1');
wire(sys,'PID BPS/1','BPS to Nm/1');
wire(sys,'Zero/1','Brake priority/1');
wire(sys,'BPS to Nm/1','Brake priority/2');
wire(sys,'APS to Nm/1','Brake priority/3');
wire(sys,'Brake priority/1','Idle at stop/1');
wire(sys,'speed_ref_kph/1','Idle at stop/2');
wire(sys,'Zero/1','Idle at stop/3');
wire(sys,'Idle at stop/1','Tq_mot_Nm/1');
wire(sys,'BPS to Nm/1','BPS_Nm/1');
end

function pid(sys,name,pos,parameters,limit,integralLimit)
expression = ['cfg.driver.' parameters];
block(sys,'Continuous/PID Controller',name,pos, ...
    'P',[expression '(1)'],'I',[expression '(2)'],'D',[expression '(3)'], ...
    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit',limit, ...
    'AntiWindupMode','clamping','LimitIntegrator','on','ExternalReset','level', ...
    'LowerIntegratorSaturationLimit','0','UpperIntegratorSaturationLimit',integralLimit);
end

function buildVehicle(sys,twoStage)
inport(sys,'Tq1_Nm',1,[23 35 55 49]);
if twoStage
    inport(sys,'BPS_Nm',2,[23 198 55 212]);
    reducer = subsystem(sys,'Two-stage reducer',[164 22 329 110]);
    buildTwoStageReducer(reducer);
    res = subsystem(sys,'Resistance',[164 188 329 262]);
    chassis = subsystem(sys,'Chassis',[443 21 580 174]);
    outport(sys,'Speed_ms',1,[735 54 767 68]);
    outport(sys,'Motor_rpm',2,[735 201 767 215]);
else
    inport(sys,'BPS_Nm',2,[23 110 55 124]);
    block(sys,'Math Operations/Gain','Gr',[165 27 225 58],'Gain','cfg.vehicle.gearRatio');
    res = subsystem(sys,'Resistance',[172 100 303 176]);
    chassis = subsystem(sys,'Chassis',[404 25 533 154]);
    outport(sys,'Speed_ms',1,[638 89 670 103]);
end

inport(res,'BPS_Nm',1,[30 154 60 168]);
inport(res,'Speed_ms',2,[30 65 60 79]);
block(res,'Math Operations/Math Function','Speed squared',[103 52 152 91],'Operator','square');
block(res,'Math Operations/Gain','Aerodynamic drag N',[189 55 247 90], ...
    'Gain','0.5*cfg.vehicle.dragCoeff*cfg.vehicle.frontArea_m2*cfg.vehicle.airDensity_kgm3');
block(res,'Sources/Constant','Rolling force N',[188 7 246 36], ...
    'Value','cfg.vehicle.rollingCoeff*cfg.vehicle.mass_kg*cfg.vehicle.gravity_ms2');
block(res,'Math Operations/Sum','Road load N',[280 45 305 83],'Inputs','++');
block(res,'Math Operations/Gain','Wheel radius',[332 48 395 80],'Gain','cfg.vehicle.wheelRadius_m');
block(res,'Math Operations/Gain','Brake speed scale',[104 104 168 136],'Gain','1/cfg.driver.brakeTanhScale_ms');
block(res,'Math Operations/Trigonometric Function','Soft stop',[199 103 255 137],'Operator','tanh');
block(res,'Math Operations/Product','Brake torque',[306 114 348 155]);
outport(res,'Td_Nm',1,[453 56 482 72]);
outport(res,'Tb_Nm',2,[453 125 482 141]);
wire(res,'Speed_ms/1','Speed squared/1');
wire(res,'Speed squared/1','Aerodynamic drag N/1');
wire(res,'Rolling force N/1','Road load N/1');
wire(res,'Aerodynamic drag N/1','Road load N/2');
wire(res,'Road load N/1','Wheel radius/1');
wire(res,'Wheel radius/1','Td_Nm/1');
wire(res,'Speed_ms/1','Brake speed scale/1');
wire(res,'Brake speed scale/1','Soft stop/1');
wire(res,'Soft stop/1','Brake torque/1');
wire(res,'BPS_Nm/1','Brake torque/2');
wire(res,'Brake torque/1','Tb_Nm/1');

inport(chassis,'Tq2_Nm',1,[25 24 55 38]);
inport(chassis,'Td_Nm',2,[25 69 55 83]);
inport(chassis,'Tb_Nm',3,[25 115 55 129]);
block(chassis,'Math Operations/Sum','Net wheel torque',[120 45 150 109],'Inputs','+--');
block(chassis,'Math Operations/Gain','Inverse inertia',[196 59 258 94], ...
    'Gain','1/(cfg.vehicle.mass_kg*cfg.vehicle.wheelRadius_m^2)');
block(chassis,'Continuous/Integrator','Wheel speed',[312 57 354 96], ...
    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf');
block(chassis,'Math Operations/Gain','Wheel radius',[407 58 466 95],'Gain','cfg.vehicle.wheelRadius_m');
outport(chassis,'Speed_ms',1,[535 68 566 84]);
wire(chassis,'Tq2_Nm/1','Net wheel torque/1');
wire(chassis,'Td_Nm/1','Net wheel torque/2');
wire(chassis,'Tb_Nm/1','Net wheel torque/3');
wire(chassis,'Net wheel torque/1','Inverse inertia/1');
wire(chassis,'Inverse inertia/1','Wheel speed/1');
wire(chassis,'Wheel speed/1','Wheel radius/1');
wire(chassis,'Wheel radius/1','Speed_ms/1');

if twoStage
    block(chassis,'Math Operations/Gain','Rad per second to rpm',[407 132 466 164],'Gain','60/(2*pi)');
    outport(chassis,'Wheel_rpm',2,[535 140 566 155]);
    wire(chassis,'Wheel speed/1','Rad per second to rpm/1');
    wire(chassis,'Rad per second to rpm/1','Wheel_rpm/1');
    goto(sys,'WheelRPM',[619 129 711 152]);
    from(sys,'WheelRPM','Wheel speed feedback',[21 75 126 98]);
    goto(sys,'MotorRPM',[351 88 426 111]);
    from(sys,'MotorRPM','Motor shaft speed',[611 197 712 220]);
    wire(sys,'Tq1_Nm/1','Two-stage reducer/1');
    wire(sys,'Two-stage reducer/1','Chassis/1');
    wire(sys,'Chassis/2','WheelRPM source/1');
    wire(sys,'Wheel speed feedback/1','Two-stage reducer/2');
    wire(sys,'Two-stage reducer/2','MotorRPM source/1');
    wire(sys,'Motor shaft speed/1','Motor_rpm/1');
else
    wire(sys,'Tq1_Nm/1','Gr/1');
    wire(sys,'Gr/1','Chassis/1');
end
wire(sys,'BPS_Nm/1','Resistance/1');
wire(sys,'Resistance/1','Chassis/2');
wire(sys,'Resistance/2','Chassis/3');
wire(sys,'Chassis/1','Speed_ms/1');
wire(sys,'Chassis/1','Resistance/2');
end

function buildTwoStageReducer(sys)
inport(sys,'Motor_torque_Nm',1,[28 54 62 70]);
inport(sys,'Wheel_rpm',2,[652 154 687 170]);
outport(sys,'Wheel_torque_Nm',1,[652 54 687 70]);
outport(sys,'Motor_rpm',2,[28 154 62 170]);
set_param([sys '/Wheel_rpm'],'Orientation','left');
set_param([sys '/Motor_rpm'],'Orientation','left');
for k = 1:2
    x = 156+270*(k-1);
    ratio = sprintf('cfg.vehicle.reducer.drivenTeeth(%d)/cfg.vehicle.reducer.drivingTeeth(%d)',k,k);
    block(sys,'Math Operations/Gain',sprintf('Stage %d torque',k), ...
        [x 43 x+100 81],'Gain',ratio);
    block(sys,'Math Operations/Gain',sprintf('Stage %d speed',k), ...
        [x 143 x+100 181],'Gain',ratio,'Orientation','left');
end
wire(sys,'Motor_torque_Nm/1','Stage 1 torque/1');
wire(sys,'Stage 1 torque/1','Stage 2 torque/1');
wire(sys,'Stage 2 torque/1','Wheel_torque_Nm/1');
wire(sys,'Wheel_rpm/1','Stage 2 speed/1');
wire(sys,'Stage 2 speed/1','Stage 1 speed/1');
wire(sys,'Stage 1 speed/1','Motor_rpm/1');
logSignal(sys,'Stage 1 torque',1,'gear_mid_torque_Nm');
logSignal(sys,'Stage 2 speed',1,'gear_mid_rpm');
logSignal(sys,'Stage 2 torque',1,'wheel_drive_torque_Nm');
logSignal(sys,'Wheel_rpm',1,'wheel_rpm');
annotation(sys,'Intermediate shaft',[278 94 405 132]);
end

function buildLeafMechanicalMotor(sys)
% The two nameplate maxima bound positive shaft torque. The shaft speed
% rating cuts propulsion at overspeed. Electrical/thermal data are unpopulated.
inport(sys,'Torque_request_Nm',1,[25 30 58 46]);
inport(sys,'Motor_rpm',2,[25 192 58 208]);
block(sys,'Math Operations/Gain','Angular speed',[105 183 178 216],'Gain','2*pi/60');
block(sys,'Sources/Constant','Corner speed rad_s',[103 125 185 151], ...
    'Value','cfg.motor.peakPower_W/cfg.motor.peakTorque_Nm');
block(sys,'Math Operations/MinMax','Speed denominator',[225 135 269 185], ...
    'Function','max','Inputs','2');
block(sys,'Sources/Constant','Peak power W',[225 79 299 104],'Value','cfg.motor.peakPower_W');
block(sys,'Math Operations/Product','Torque envelope Nm',[342 89 393 142],'Inputs','*/');
block(sys,'Sources/Constant','Zero',[334 21 377 47],'Value','0');
block(sys,'Signal Routing/Switch','Input shaft speed limit',[445 60 505 125], ...
    'Criteria','u2 >= Threshold','Threshold','cfg.vehicle.reducer.inputSpeedMax_rpm');
block(sys,'Discontinuities/Saturation Dynamic','Positive drive torque',[555 19 623 78]);
block(sys,'Math Operations/Product','Shaft power',[671 128 714 171]);
outport(sys,'Shaft_torque_Nm',1,[776 36 812 52]);
outport(sys,'Motor_speed_rpm',2,[776 230 812 246]);
outport(sys,'Available_torque_Nm',3,[776 85 812 101]);
outport(sys,'Shaft_power_W',4,[776 143 812 159]);
wire(sys,'Motor_rpm/1','Angular speed/1');
wire(sys,'Angular speed/1','Speed denominator/2');
wire(sys,'Corner speed rad_s/1','Speed denominator/1');
wire(sys,'Peak power W/1','Torque envelope Nm/1');
wire(sys,'Speed denominator/1','Torque envelope Nm/2');
wire(sys,'Zero/1','Input shaft speed limit/1');
wire(sys,'Motor_rpm/1','Input shaft speed limit/2');
wire(sys,'Torque envelope Nm/1','Input shaft speed limit/3');
wire(sys,'Input shaft speed limit/1','Positive drive torque/1');
wire(sys,'Torque_request_Nm/1','Positive drive torque/2');
wire(sys,'Zero/1','Positive drive torque/3');
wire(sys,'Positive drive torque/1','Shaft_torque_Nm/1');
wire(sys,'Positive drive torque/1','Shaft power/1');
wire(sys,'Angular speed/1','Shaft power/2');
wire(sys,'Shaft power/1','Shaft_power_W/1');
wire(sys,'Motor_rpm/1','Motor_speed_rpm/1');
wire(sys,'Input shaft speed limit/1','Available_torque_Nm/1');
end

function buildMotor(sys,root,twoStage)
inport(sys,'Tq_mot_Nm',1,[24 83 54 99]);
goto(sys,'RPM',[310 655 376 680]);
if twoStage
    inport(sys,'Motor_rpm',2,[24 660 54 675]);
    wire(sys,'Motor_rpm/1','RPM source/1');
else
    inport(sys,'Speed_ms',2,[24 660 54 675]);
    block(sys,'Math Operations/Gain','Wheel rpm',[102 650 176 685], ...
        'Gain','60/(2*pi*cfg.vehicle.wheelRadius_m)');
    block(sys,'Math Operations/Gain','Gr',[216 650 268 685],'Gain','cfg.vehicle.gearRatio');
    wire(sys,'Speed_ms/1','Wheel rpm/1');
    wire(sys,'Wheel rpm/1','Gr/1');
    wire(sys,'Gr/1','RPM source/1');
end
from(sys,'RPM','Limit speed',[111 137 176 155]);
from(sys,'TPM','Limit temp',[111 169 176 187]);
lookup(sys,'Maximum torque',[235 130 371 193],'maxTorque_Nm',2);
block(sys,'Math Operations/MinMax','Torque limit',[420 76 465 120],'Function','min','Inputs','2');
wire(sys,'Tq_mot_Nm/1','Torque limit/1');
wire(sys,'Maximum torque/1','Torque limit/2');
wire(sys,'Limit speed/1','Maximum torque/1');
wire(sys,'Limit temp/1','Maximum torque/2');
goto(sys,'Tqm',[524 116 585 140]);
wire(sys,'Torque limit/1','Tqm source/1');

specs = {'Copper loss','copper_W';'Stator iron loss','statorIron_W'; ...
    'Rotor iron loss','rotorIron_W';'Efficiency','efficiency_pct'};
for i = 1:size(specs,1)
    y = 210+88*(i-1);
    name = specs{i,1};
    lookup(sys,name,[360 y 490 y+65],specs{i,2},3);
    tableInputs(sys,name,y);
end
current = subsystem(sys,'Current monitor',[360 563 490 629]);
for k = 1:3
    inport(current,sprintf('Input_%d',k),k,[23 20+40*k 55 35+40*k]);
end
lookup(current,'Current RMS',[128 52 275 163],'current_Arms',3);
outport(current,'Arms',1,[336 100 367 115]);
for k = 1:3
    wire(current,sprintf('Input_%d/1',k),sprintf('Current RMS/%d',k));
end
wire(current,'Current RMS/1','Arms/1');
tableInputs(sys,'Current monitor',563);

block(sys,'Signal Routing/Mux','Loss vector',[553 224 559 412],'Inputs','3');
wire(sys,'Copper loss/1','Loss vector/1');
wire(sys,'Stator iron loss/1','Loss vector/2');
wire(sys,'Rotor iron loss/1','Loss vector/3');
temp = subsystem(sys,'Temperature',[662 267 787 394]);
buildTemperature(temp,root);
from(sys,'RPM','Thermal speed',[583 368 641 392]);
wire(sys,'Loss vector/1','Temperature/1');
wire(sys,'Thermal speed/1','Temperature/2');
block(sys,'Sources/Constant','Fixed value',[583 447 642 476],'Value','lookupFixed_degC');
block(sys,'Sources/Constant','Use fixed',[583 488 642 517], ...
    'Value','double(lookupFixed_degC >= 0)');
block(sys,'Signal Routing/Switch','LUT temperature',[723 436 773 526], ...
    'Criteria','u2 > Threshold','Threshold','0');
wire(sys,'Fixed value/1','LUT temperature/1');
wire(sys,'Use fixed/1','LUT temperature/2');
wire(sys,'Temperature/1','LUT temperature/3');
goto(sys,'TPM',[791 482 851 510]);
wire(sys,'LUT temperature/1','TPM source/1');
from(sys,'RPM','RPM output',[719 586 792 608]);

names = {'Tq1_Nm','Losses_W','T_PM_degC','T_slot_degC','Efficiency_pct', ...
    'rpm_motor','Current_Arms','Tq_max_Nm','T_lookup_degC'};
sources = {'Torque limit/1','Loss vector/1','Temperature/1','Temperature/2', ...
    'Efficiency/1','RPM output/1','Current monitor/1','Maximum torque/1','LUT temperature/1'};
ys = [87 195 296 342 468 595 629 154 514];
for i = 1:numel(names)
    outport(sys,names{i},i,[940 ys(i) 973 ys(i)+15]);
    wire(sys,sources{i},[names{i} '/1']);
end
annotation(sys,'LUT axes: torque [Nm], speed [rpm], PM temperature [degC]', [358 168 692 201]);
end

function tableInputs(sys,name,y)
tags = {'Tqm','RPM','TPM'};
for i = 1:3
    source = sprintf('%s in%d',name,i);
    from(sys,tags{i},source,[252 y+4+17*(i-1) 312 y+19+17*(i-1)]);
    wire(sys,[source '/1'],sprintf('%s/%d',name,i));
end
end

function buildTemperature(sys,root)
inport(sys,'Losses_W',1,[30 24 63 39]);
inport(sys,'rpm_motor',2,[30 58 63 73]);
block(sys,'Discrete/Zero-Order Hold','Losses sample',[107 15 173 46], ...
    'SampleTime','cfg.thermal.step_s');
block(sys,'Discrete/Zero-Order Hold','Speed sample',[107 51 173 82], ...
    'SampleTime','cfg.thermal.step_s');
block(sys,'Discrete/Unit Delay','Temperature state',[562 85 629 138], ...
    'InitialCondition','repmat(cfg.thermal.initial_degC,7,1)','SampleTime','cfg.thermal.step_s');
block(sys,'User-Defined Functions/MATLAB Function','LPTN implicit step',[358 9 501 328]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',[sys '/LPTN implicit step']);
chart.Script = fileread(fullfile(root,'traction_thermal_step.m'));
wire(sys,'Losses_W/1','Losses sample/1');
wire(sys,'rpm_motor/1','Speed sample/1');
wire(sys,'Losses sample/1','LPTN implicit step/2');
wire(sys,'Speed sample/1','LPTN implicit step/3');
wire(sys,'Temperature state/1','LPTN implicit step/1');
wire(sys,'LPTN implicit step/1','Temperature state/1');
values = {'Capacity','cfg.thermal.C_JK'; ...
    'Connections','[cfg.thermal.edgeFrom cfg.thermal.edgeTo]'; ...
    'Conductance','1./cfg.thermal.R_KW'; ...
    'Convection factor','cfg.thermal.speedSensitivity'; ...
    'Convection speed','[cfg.thermal.speedRef_rpm cfg.thermal.speedExponent]'; ...
    'Ambient temp','cfg.thermal.ambient_degC'; ...
    'Thermal step','cfg.thermal.step_s'; ...
    'Stator heat shares','cfg.thermal.statorIronShare'};
for k = 1:size(values,1)
    y = 96+30*(k-1);
    name = values{k,1};
    block(sys,'Sources/Constant',name,[202 y 301 y+25], ...
        'Value',values{k,2},'VectorParams1D','off');
    wire(sys,[name '/1'],sprintf('LPTN implicit step/%d',k+3));
end
for k = 1:2
    y = 175+65*(k-1);
    nodes = {'PM','Slot'};
    names = {'T_PM_degC','T_slot_degC'};
    gain = {'[0 0 0 0 0 0 1]','[0 1 0 0 0 0 0]'};
    block(sys,'Math Operations/Gain',nodes{k},[660 y 722 y+31], ...
        'Gain',gain{k},'Multiplication','Matrix(K*u)');
    outport(sys,names{k},k,[787 y+8 815 y+23]);
    wire(sys,'Temperature state/1',[nodes{k} '/1']);
    wire(sys,[nodes{k} '/1'],[names{k} '/1']);
end
annotation(sys,'Fig. 5 and Fig. 7  |  state held for one thermal step', [446 333 791 361]);
end

function checkTables(lut)
fields = {'rpm','temperature_degC','torque_Nm'};
for k = 1:numel(fields)
    v = lut.(fields{k});
    assert(isvector(v) && numel(v) >= 2 && all(isfinite(v)) && all(diff(v) > 0), ...
        'Invalid LUT breakpoints in %s.',fields{k});
end
shape = [numel(lut.torque_Nm) numel(lut.rpm) numel(lut.temperature_degC)];
validateattributes(lut.maxTorque_Nm,{'double'},{'size',shape(2:3),'finite','nonnegative','real'});
fields = {'copper_W','statorIron_W','rotorIron_W','efficiency_pct','current_Arms'};
for k = 1:numel(fields)
    validateattributes(lut.(fields{k}),{'double'},{'size',shape,'finite','nonnegative','real'},mfilename,fields{k});
end
assert(max(lut.maxTorque_Nm,[],'all') <= max(lut.torque_Nm) && ...
    max(lut.efficiency_pct,[],'all') <= 100,'Invalid LUT torque or efficiency range.');
end

function lookup(sys,name,pos,field,dimensions)
options = {'NumberOfTableDimensions',num2str(dimensions),'Table',['lut.' field], ...
    'ExtrapMethod','Clip'};
if dimensions == 3
    options = [options {'BreakpointsForDimension1','lut.torque_Nm', ...
        'BreakpointsForDimension2','lut.rpm','BreakpointsForDimension3','lut.temperature_degC'}];
else
    options = [options {'BreakpointsForDimension1','lut.rpm','BreakpointsForDimension2','lut.temperature_degC'}];
end
block(sys,'Lookup Tables/n-D Lookup Table',name,pos,options{:});
end

function sys = subsystem(parent,name,pos)
sys = block(parent,'Ports & Subsystems/Subsystem',name,pos);
Simulink.SubSystem.deleteContents(sys);
end

function inport(sys,name,index,pos)
block(sys,'Ports & Subsystems/In1',name,pos,'Port',num2str(index));
end

function outport(sys,name,index,pos)
block(sys,'Ports & Subsystems/Out1',name,pos,'Port',num2str(index));
end

function goto(sys,tag,pos)
block(sys,'Signal Routing/Goto',[tag ' source'],pos,'GotoTag',tag,'TagVisibility','local');
end

function from(sys,tag,name,pos)
block(sys,'Signal Routing/From',name,pos,'GotoTag',tag);
end

function full = block(sys,lib,name,pos,varargin)
full = [sys '/' name];
add_block(['simulink/' lib],full,'Position',pos,varargin{:});
end

function wire(sys,src,dst)
add_line(sys,src,dst,'autorouting','on');
end

function logSignal(sys,name,num,label)
ports = get_param([sys '/' name],'PortHandles');
p = ports.Outport(num);
set_param(p,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',label);
end

function annotation(sys,message,pos)
item = Simulink.Annotation(sys,sprintf('%s',strrep(message,'\n',newline)));
item.Position = pos;
item.FontSize = 11;
end
