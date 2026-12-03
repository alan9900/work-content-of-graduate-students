function maxTraceError = export_nsga2_model
% Save the selected staged configuration in a runnable copy of the research model.
root = research_setup;
model = 'cltcp_nsga2_staged';
target = fullfile(root,[model '.slx']);
resultDir = fullfile(root,'results','NSGA2_staged');
selected = load(fullfile(resultDir,'selected_design.mat'),'researchConfig','researchDesign');
reference = readtable(fullfile(resultDir,'selected_cycle.csv'));
comparison = readtable(fullfile(resultDir,'comparison.csv'),'TextType','string');
expected = research_objectives(comparison(comparison.design=="nsga2",:));
assert(~bdIsLoaded(model),'Close the saved model before refreshing its configuration.');
if ~isfile(target)
    copyfile(fullfile(root,'cltcp_codesign.slx'),target);
end
load_system(target);
cleanup = onCleanup(@()close_system(model,0));
set_param(model,'InitFcn',sprintf('research_init(''%s'');',model));
ws = get_param(model,'ModelWorkspace');
ws.assignin('researchConfig',selected.researchConfig);
ws.assignin('researchDesign',selected.researchDesign);
save_system(model);
close_system(model,0);

load_system(target);
out = sim(model);
assert(isequal(size(out.researchTrace),size(reference{:,2:end})));
maxTraceError = max(abs(out.researchTrace-reference{:,2:end}),[],'all');
assert(maxTraceError<1e-6,'The independently reloaded model differs from the selected full-cycle result.');
plant = get_param([model '/Thermal states'],'UserData');
nIntervals = height(reference);
outputCount = width(reference)-1;
energy_kWh = sum(out.researchTrace(:,strcmp(research_columns,'terminal_W')))*plant.c.h/3.6e6;
systemMass_kg = plant.motorMass + plant.gearMass;
emScore = plant.score;
assert(isequal(size(expected),[1 3]) && max(abs([systemMass_kg,energy_kWh,-emScore]-expected))<1e-9, ...
    'The saved model objectives differ from the selected design.');
writetable(table(nIntervals,outputCount,maxTraceError,energy_kWh,systemMass_kg,emScore), ...
    fullfile(resultDir,'saved_model_check.csv'));
end
