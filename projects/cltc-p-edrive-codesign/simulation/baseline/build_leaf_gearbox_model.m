function model = build_leaf_gearbox_model(gear,mapCheck)
% Derive a separate gearbox-temperature variant of the packaged LEAF vehicle.
root = traction_runtime(); cfg = leaf2012_parameters();
if nargin < 1, gear = leaf_gearbox_parameters(cfg); end
if nargin < 2, [gear,mapCheck] = build_gearbox_mesh_maps(gear); end
model = 'traction_leaf2012_gear_thermal';
file = fullfile(root,[model '.slx']);
createdHere = ~isfile(file);
if createdHere
    assert(~bdIsLoaded(model),'A model with the variant name is already open.');
    copyfile(fullfile(root,'traction_leaf2012.slx'),file);
end
load_system(file);
assert(strcmpi(get_param(model,'FileName'),file) && strcmp(get_param(model,'Dirty'),'off'), ...
    'Another copy or an edited variant is open.');
try
    populate(model,gear,mapCheck,cfg,root);
    save_system(model,file);
catch issue
    close_system(model,0);
    % Discard only the unsolved copy created by this invocation.
    if createdHere && isfile(file), delete(file); end
    rethrow(issue);
end
end

function populate(model,gear,mapCheck,cfg,root)
ws = get_param(model,'ModelWorkspace');
cfg.simulation.mechanicalOnly = true;
assignin(ws,'cfg',cfg);
assignin(ws,'gear',gear);
assignin(ws,'gearMapCheck',mapCheck);
old = readtable(fullfile(root,'results','LEAF2012','CLTC-P_electrothermal','CLTC-P_electrothermal_1s.csv'));
assignin(ws,'gearMotorCase',[old.time_s old.housing_C]);
sys = [model '/Vehicle/Two-stage reducer'];
lines = find_system(sys,'FindAll','on','SearchDepth',1,'Type','line');
% Only delete roots of signal trees; deleting one root also removes its branches.
for h = reshape(lines,1,[])
    if ishandle(h) && get_param(h,'LineParent')==-1, delete_line(h); end
end
blocks = find_system(sys,'SearchDepth',1,'Type','block');
for j = 2:numel(blocks)
    if ~ismember(get_param(blocks{j},'BlockType'),{'Inport','Outport'}), delete_block(blocks{j}); end
end
notes = find_system(sys,'FindAll','on','SearchDepth',1,'Type','annotation');
for h = reshape(notes,1,[]), delete(h); end
set_param([sys '/Motor_torque_Nm'],'Position',[20 48 50 62],'Orientation','right');
set_param([sys '/Wheel_rpm'],'Position',[20 112 50 126],'Orientation','right');
set_param([sys '/Wheel_torque_Nm'],'Position',[550 38 580 52]);
set_param([sys '/Motor_rpm'],'Position',[550 385 580 399],'Orientation','right');
addCalc(sys,'Gear and bearing losses',[160 37 340 177], ...
    "function [wheel,mid,loss,Q,parts,diagnostics] = fcn(torque,rpm,T,gear)" + newline + ...
    "[wheel,mid,loss,Q,parts,diagnostics] = gearbox_losses(torque,rpm,T,gear);" + newline + "end");
addCalc(sys,'Thermal conductances',[160 211 340 310], ...
    "function [rate,boundary] = fcn(Q,T,rpm,motorCase,gear)" + newline + ...
    "[rate,boundary] = gearbox_thermal_rate(Q,T,rpm,motorCase,gear);" + newline + "end");
add_block('simulink/Continuous/Integrator',[sys '/Node temperatures'], ...
    'Position',[412 215 453 251],'InitialCondition','gear.initial_C');
add_block('simulink/Sources/From Workspace',[sys '/EM61 casing boundary'], ...
    'Position',[17 279 115 309],'VariableName','gearMotorCase','Interpolate','on','OutputAfterFinalValue','Holding final value');
add_block('simulink/Math Operations/Gain',[sys '/Stage 2 speed'], ...
    'Position',[158 375 244 408],'Gain','gear.ratio(2)');
add_block('simulink/Math Operations/Gain',[sys '/Stage 1 speed'], ...
    'Position',[338 375 424 408],'Gain','gear.ratio(1)');
wire(sys,'Motor_torque_Nm/1','Gear and bearing losses/1');
wire(sys,'Wheel_rpm/1','Gear and bearing losses/2');
wire(sys,'Node temperatures/1','Gear and bearing losses/3');
wire(sys,'Gear and bearing losses/1','Wheel_torque_Nm/1');
wire(sys,'Gear and bearing losses/4','Thermal conductances/1');
wire(sys,'Node temperatures/1','Thermal conductances/2');
wire(sys,'Wheel_rpm/1','Thermal conductances/3');
wire(sys,'EM61 casing boundary/1','Thermal conductances/4');
wire(sys,'Thermal conductances/1','Node temperatures/1');
wire(sys,'Wheel_rpm/1','Stage 2 speed/1');
wire(sys,'Stage 2 speed/1','Stage 1 speed/1');
wire(sys,'Stage 1 speed/1','Motor_rpm/1');
out = {'Gear and bearing losses',2,'gear_mid_torque_Nm'; ...
    'Gear and bearing losses',3,'gear_loss_W';'Gear and bearing losses',5,'bearing_parts_W'; ...
    'Gear and bearing losses',6,'gear_diagnostics';'Thermal conductances',2,'gear_boundary_W'};
for j = 1:size(out,1)
    y = 58+j*28;
    add_block('simulink/Sinks/Terminator',[sys '/' out{j,3}],'Position',[555 y 575 y+17],'ShowName','off');
    wire(sys,sprintf('%s/%d',out{j,1},out{j,2}),[out{j,3} '/1']);
    logPort(sys,out{j,1},out{j,2},out{j,3});
end
logPort(sys,'Gear and bearing losses',1,'wheel_drive_torque_Nm');
logPort(sys,'Stage 2 speed',1,'gear_mid_rpm');
logPort(sys,'Wheel_rpm',1,'wheel_rpm');
logPort(sys,'Node temperatures',1,'gear_nodes_C');
logPort(sys,'EM61 casing boundary',1,'gear_motor_case_C');
set_param(model,'SimulationCommand','update');
end

function addCalc(sys,name,pos,script)
path = [sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',path);
chart.Script = char(script);
data = find(chart,'-isa','Stateflow.Data','Name','gear');
if isempty(data), data = Stateflow.Data(chart); data.Name = 'gear'; end
data.Scope = 'Parameter'; data.Tunable = false;
% Anchor dimensions at the temperature integrator feedback and diagnostic ports.
if strcmp(name,'Gear and bearing losses')
    ports = {'wheel',1;'mid',1;'loss',12;'Q',11;'parts',4;'diagnostics',3;'torque',1;'rpm',1;'T',11};
else
    ports = {'rate',11;'boundary',2;'Q',11;'T',11;'rpm',1;'motorCase',1};
end
for j = 1:size(ports,1)
    port = find(chart,'-isa','Stateflow.Data','Name',ports{j,1});
    port.Props.Array.Size = sprintf('[%d 1]',ports{j,2});
end
end

function wire(sys,src,dst)
add_line(sys,src,dst,'autorouting','on');
end

function logPort(sys,block,number,name)
h = get_param([sys '/' block],'PortHandles');
set_param(h.Outport(number),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name);
end
