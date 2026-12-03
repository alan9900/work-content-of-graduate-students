function [researchConfig,researchDesign]=load_nsga2_design(mode)
% Load a verified compromise into the existing model workspace, ready to run.
if nargin==0, mode="staged"; end
mode=string(mode); assert(any(mode==["uniform","staged"]));
root=research_setup; folder=fullfile(root,'results','NSGA2');
if mode=="staged", folder=fullfile(root,'results','NSGA2_staged'); end
file=fullfile(folder,'selected_design.mat');
if isfile(file)
    cfg=load(file); researchConfig=cfg.researchConfig; researchDesign=cfg.researchDesign;
else
    assert(mode=="uniform",'Run the staged NSGA-II search first.');
    t=readtable(fullfile(folder,'comparison.csv'),'TextType','string');
    researchConfig=research_inputs;
    researchDesign=t{t.design=="nsga2",{'stack_mm','gap_mm','stage1WheelTeeth','gearScale'}};
end
model='cltcp_codesign'; load_system(fullfile(root,[model '.slx']));
ws=get_param(model,'ModelWorkspace');
ws.assignin('researchConfig',researchConfig);
ws.assignin('researchDesign',researchDesign);
end
