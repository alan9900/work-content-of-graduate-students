function run_research
root = research_setup;
folder = fullfile(root,'results');
if ~isfolder(folder), mkdir(folder); end
c = research_inputs; a = research_prepare(c,c.x0);
t = research_cycle(a); base = research_summary(a,t);
writetable(t,fullfile(folder,'baseline_cycle.csv'));
writetable(base,fullfile(folder,'baseline_summary.csv'));
% Populate the Simulink artifact on first build. Existing user edits are preserved.
model = 'cltcp_codesign';
wasOpen = bdIsLoaded(model);
if ~isfile(fullfile(root,[model '.slx'])), build_research_model; end
load_system(fullfile(root,[model '.slx']));
if ~wasOpen, cleanupModel = onCleanup(@()close_system(model,0)); end %#ok<NASGU>
ws = get_param(model,'ModelWorkspace');
ws.assignin('researchConfig',c); ws.assignin('researchDesign',c.x0);
out = sim(model);
simError = max(abs(out.researchTrace-t{:,2:end}),[],'all');
assert(isequal(size(out.researchTrace),[height(t),width(t)-1]) && simError<1e-6);
% Half-step check uses the same linear speed interpolation and interval means.
fine = c; fine.h = c.h/2;
af = research_prepare(fine,c.x0); tf = research_cycle(af); sf = research_summary(af,tf);
% Direct native gearbox evaluation at 16 evenly spaced moving operating points.
moving = find(t.motor_rpm>50);
ids = moving(round(linspace(1,numel(moving),16)));
native = zeros(numel(ids),1); approx = native;
for i = 1:numel(ids)
    k = ids(i); oil = c.initial_C;
    if k>1, oil = t.oil_C(k-1); end
    if ~c.dynamicOil, oil=c.referenceOil_C; end
    [~,~,loss] = gearbox_losses(t.motorTorque_Nm(k),t.wheel_rpm(k),oil*ones(11,1),a.g.p);
    native(i) = sum(loss);
    approx(i) = sum(t{k,{'mesh1_W','mesh2_W','bearing_W','churning_W'}});
end
v = table(simError,height(t),base.maxHeatResidual_W,base.maxDriveResidual_W, ...
    sf.terminal_kWh-base.terminal_kWh,sf.hotspot_C-base.hotspot_C,sf.oil_C-base.oil_C, ...
    max(abs(native-approx)),sqrt(mean((native-approx).^2)), ...
    'VariableNames',{'simulinkMaxAbsDiff','intervalCount','heatBalanceMax_W','driveBalanceMax_W', ...
    'halfStepEnergyDelta_kWh','halfStepHotspotDelta_C','halfStepOilDelta_C','gearMapMaxAbs_W','gearMapRMSE_W'});
[d,fit,sens] = research_study(c);
writetable(d,fullfile(folder,'designs.csv'));
writetable(d(d.pareto,:),fullfile(folder,'pareto.csv'));
writetable(fit,fullfile(folder,'surrogate_holdout.csv'));
writetable(sens,fullfile(folder,'sensitivity.csv'));
% Select each mode's finite-set compromise and report that same design under both modes.
pick = d([],:);
pick.selectedUnderDynamicOil = false(0,1);
compromiseTrace = t([],:);
v.compromiseSimulinkMaxAbsDiff = NaN;
for mode = [false true]
    front = d(d.dynamicOil==mode & d.pareto,:);
    if isempty(front), continue; end
    scores = research_objectives(front);
    [~,idx] = min(sum((scores-min(scores))./max(range(scores),eps),2));
    keys = {'stack_mm','gap_mm','stage1WheelTeeth','gearScale'};
    both = d(ismember(d{:,keys},front{idx,keys},'rows'),:);
    both.selectedUnderDynamicOil(:) = mode;
    pick = [pick;both]; %#ok<AGROW>
    if mode
        x = front{idx,keys};
        aSelected = research_prepare(c,x);
        aSelected.c.dynamicOil = true;
        compromiseTrace = research_cycle(aSelected);
        selectedConfig = c; selectedConfig.dynamicOil = true;
        ws.assignin('researchConfig',selectedConfig); ws.assignin('researchDesign',x);
        check = sim(model);
        v.compromiseSimulinkMaxAbsDiff = max(abs(compromiseTrace{:,2:end}-check.researchTrace),[],'all');
        assert(v.compromiseSimulinkMaxAbsDiff<1e-6);
        ws.assignin('researchConfig',c); ws.assignin('researchDesign',c.x0);
    end
end
writetable(v,fullfile(folder,'verification.csv'));
writetable(pick,fullfile(folder,'oil_mode_reassessment.csv'));
writetable(compromiseTrace,fullfile(folder,'compromise_cycle.csv'));
plot_research_cycle(t,d,folder);
fprintf('Completed %d paired designs, %d dynamic feasible, %d dynamic Pareto.\n', ...
    height(d)/2,nnz(d.dynamicOil & d.feasible),nnz(d.dynamicOil & d.pareto));
disp(base); disp(v);
end
