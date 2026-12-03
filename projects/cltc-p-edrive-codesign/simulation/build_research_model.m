function build_research_model
root = research_setup;
model = 'cltcp_codesign';
load_system('simulink');
if bdIsLoaded(model), close_system(model,0); end
new_system(model);
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','intervalSeconds', ...
    'StopTime','lastIntervalStart','InitFcn','research_init(''cltcp_codesign'');', ...
    'SaveOutput','off','SignalLogging','off','SaveTime','on','ReturnWorkspaceOutputs','on');
ws = get_param(model,'ModelWorkspace');
ws.assignin('intervalSeconds',1); ws.assignin('lastIntervalStart',1799);
add_block('simulink/Sources/From Workspace',[model '/CLTC-P interval duty'], ...
    'VariableName','taskSignal','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'SampleTime','intervalSeconds','Position',[30 110 160 150]);
names = {'Wheel demand','Two-stage reducer','EM61 losses','Motor and gear thermal networks','Cycle measurements'};
positions = {[220 105 350 155],[440 100 590 185],[675 88 810 183],[905 122 1110 230],[1180 35 1360 150]};
for i = 1:numel(names)
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/' names{i}], ...
        'FunctionName','research_block','Parameters',num2str(i),'Position',positions{i});
end
add_block('simulink/Discrete/Unit Delay',[model '/Thermal states'], ...
    'SampleTime','intervalSeconds','InitialCondition','initialTemperature','Position',[655 318 810 365]);
add_block('simulink/Sinks/To Workspace',[model '/Interval results'], ...
    'VariableName','researchTrace','SaveFormat','Array','Position',[1415 70 1545 115]);
connections = {
    'CLTC-P interval duty/1','Wheel demand/1';
    'Wheel demand/1','Two-stage reducer/1'; 'Thermal states/1','Two-stage reducer/2';
    'Wheel demand/1','EM61 losses/1';'Two-stage reducer/1','EM61 losses/2';'Thermal states/1','EM61 losses/3';
    'Wheel demand/1','Motor and gear thermal networks/1';'Two-stage reducer/1','Motor and gear thermal networks/2';
    'EM61 losses/1','Motor and gear thermal networks/3';'Thermal states/1','Motor and gear thermal networks/4';
    'Motor and gear thermal networks/1','Thermal states/1';
    'Wheel demand/1','Cycle measurements/1';'Two-stage reducer/1','Cycle measurements/2';
    'EM61 losses/1','Cycle measurements/3';'Motor and gear thermal networks/1','Cycle measurements/4';
    'Motor and gear thermal networks/2','Cycle measurements/5';'Cycle measurements/1','Interval results/1'};
for i = 1:size(connections,1), add_line(model,connections{i,1},connections{i,2},'autorouting','on'); end
set_param(model,'ZoomFactor','FitSystem');
save_system(model,fullfile(root,[model '.slx']));
end
