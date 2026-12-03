function run_coupled_cycle
% Run the selected Simulink design and trace the feedback at every step.
root = research_setup;
model = 'cltcp_thermal_coupled';
modelFile = fullfile(root,[model '.slx']);
if ~isfile(modelFile)
    createMonitoredModel(root,model,modelFile);
end
wasLoaded = bdIsLoaded(model);
load_system(modelFile);
if ~wasLoaded
    closeModel = onCleanup(@()close_system(model,0)); %#ok<NASGU>
end
out = sim(model);
plant = get_param([model '/Thermal states'],'UserData');
step = plant.c.h;
trace = array2table(out.researchTrace,'VariableNames',research_columns);
trace = addvars(trace,out.tout(:)+step,'Before',1,'NewVariableNames','intervalEnd_s');

% Unit Delay supplies the temperatures for the losses in the current interval.
before = out.lossTemperatureTrace;
after = out.updatedTemperatureTrace;
assert(isequal(out.tout(:),plant.t));
assert(isequal(size(before),size(after),[height(trace),numel(plant.initial)]));
assert(all(isfinite([before,after]),'all'));
assert(max(abs(before(1,:)'-plant.initial))<1e-10);
stateLinkError = max(abs(before(2:end,:)-after(1:end-1,:)),[],'all');
assert(stateLinkError<1e-10,'End-of-step temperatures did not feed the next interval.');
matlabTrace = research_cycle(plant);
traceError = max(abs(trace{:,:}-matlabTrace{:,:}),[],'all');
assert(traceError<1e-6,'Simulink and MATLAB traces differ.');

n = plant.n;
trace.windingLossInput_C = before(:,1:n)*plant.source(:,1);
trace.magnetLossInput_C = before(:,plant.pm);
trace.oilLossInput_C = before(:,n+10);
if ~plant.c.dynamicOil, trace.oilLossInput_C(:)=plant.c.referenceOil_C; end
trace.motorCaseAtStart_C = before(:,plant.case);
trace.gearCaseAtStart_C = before(:,n+11);
trace = addLossTotals(trace);
trace.heatStored_W = (after-before)*[plant.capacity;plant.g.p.capacity(:)]/step;
caseFlux = plant.g.p.GcaseMotor*(trace.gearCaseAtStart_C-trace.motorCaseAtStart_C);
caseFluxError = max(abs(trace.gearToMotor_W-caseFlux));
powerError = max(abs(trace.terminal_W-trace.wheelPower_W-trace.frictionBrake_W-trace.systemLoss_W));
heatError = max(abs(trace.heatStored_W+trace.rejectedHeat_W-trace.systemLoss_W));
assert(caseFluxError<1e-9 && powerError<1e-5 && heatError<1e-5,'Cycle conservation check failed.');

summary = research_summary(plant,trace);
summary.duration_s = trace.intervalEnd_s(end);
summary.step_s = step;
summary.initial_C = plant.c.initial_C;
summary.coolantAndAmbient_C = plant.c.boundary_C;
summary.caseConductance_W_per_K = plant.g.p.GcaseMotor;
summary.peakVehicleSpeed_kph = max(trace.speed_kph);
summary.peakMotorSpeed_rpm = max(trace.motor_rpm);
summary.peakMotorTorque_Nm = max(trace.motorTorque_Nm);
summary.peakMotorShaftPower_kW = max(trace.shaftPower_W)/1000;
summary.peakTerminalPower_kW = max(trace.terminal_W)/1000;
summary.motorCasePeak_C = max(trace.motorCase_C);
summary.windingLossInputPeak_C = max(trace.windingLossInput_C);
summary.magnetLossInputPeak_C = max(trace.magnetLossInput_C);
summary.oilLossInputPeak_C = max(trace.oilLossInput_C);
toWh = step/3600;
traction = trace.wheelPower_W>0;
summary.wheelPositiveWork_Wh = sum(trace.wheelPower_W(traction))*toWh;
summary.wheelBrakingWork_Wh = -sum(min(trace.wheelPower_W,0))*toWh;
summary.frictionBrake_Wh = sum(trace.frictionBrake_W)*toWh;
summary.motorShaftWork_Wh = sum(trace.shaftPower_W)*toWh;
summary.motorCycleEfficiency_pct = 100*summary.motorShaftWork_Wh/(1000*summary.terminal_kWh);
summary.gearTractionEfficiency_pct = 100*sum(trace.wheelPower_W(traction))/sum(trace.shaftPower_W(traction));
summary.wheelWorkOverTerminalEnergy_pct = 100*summary.wheelPositiveWork_Wh/(1000*summary.terminal_kWh);
summary.totalLoss_Wh = summary.motorLoss_Wh+summary.gearLoss_Wh;
summary.netHeatGearToMotor_Wh = sum(trace.gearToMotor_W)*toWh;
summary.peakHeatGearToMotor_W = max(trace.gearToMotor_W);
summary.heatRejected_Wh = sum(trace.rejectedHeat_W)*toWh;
summary.heatStored_Wh = sum(trace.heatStored_W)*toWh;
summary.simulinkMatlabMaxDifference = traceError;
summary.temperatureStepLinkMaxError_C = stateLinkError;
summary.caseFluxMaxError_W = caseFluxError;
summary.terminalPowerMaxResidual_W = powerError;
summary.totalHeatMaxResidual_W = heatError;

channels = ["copper_W";"statorYoke_W";"statorTooth_W";"rotorYoke_W";"rotorPole_W";"magnet_W"; ...
    "mesh1_W";"mesh2_W";"bearing_W";"churning_W"];
power = trace{:,cellstr(channels)};
[peak_W,index] = max(power,[],1);
parts = table(channels,sum(power,1)'*toWh,peak_W',trace.intervalEnd_s(index(:)), ...
    'VariableNames',{'channel','cycleLoss_Wh','peakPower_W','peakTime_s'});
assert(abs(sum(parts.cycleLoss_Wh)-summary.totalLoss_Wh)<1e-9);

[comparison,fixedTrace] = feedbackComparison(plant,trace);
folder = fullfile(root,'results','thermal_coupled');
if ~isfolder(folder), mkdir(folder); end
writetable(trace,fullfile(folder,'cycle_trace.csv'));
writetable(summary,fullfile(folder,'cycle_summary.csv'));
writetable(parts,fullfile(folder,'loss_breakdown.csv'));
writetable(comparison,fullfile(folder,'feedback_comparison.csv'));
writetable(fixedTrace,fullfile(folder,'fixed_temperature_trace.csv'));
disp(summary(:,{'duration_s','distance_km','terminal_kWh','kWh_per_100km', ...
    'motorLoss_Wh','gearLoss_Wh','peakMotorTorque_Nm','peakMotorSpeed_rpm','feasible'}));
disp(comparison);
end

function createMonitoredModel(root,model,target)
% Save a separate model with the same physical subsystem and two trace points.
staging = tempname(fullfile(root,'_work'));
mkdir(staging);
file = fullfile(staging,[model '.slx']);
copyfile(fullfile(root,'cltcp_nsga2_staged.slx'),file);
load_system(file);
cleanup = onCleanup(@()close_system(model,0));
set_param(model,'InitFcn',sprintf('research_init(''%s'');',model));
add_block('simulink/Sinks/To Workspace',[model '/Temperatures used by losses'], ...
    'VariableName','lossTemperatureTrace','SaveFormat','Array','Position',[1415 300 1590 345]);
add_block('simulink/Sinks/To Workspace',[model '/Updated temperatures'], ...
    'VariableName','updatedTemperatureTrace','SaveFormat','Array','Position',[1415 190 1590 235]);
add_line(model,'Thermal states/1','Temperatures used by losses/1','autorouting','on');
add_line(model,'Motor and gear thermal networks/1','Updated temperatures/1','autorouting','on');
set_param(model,'ZoomFactor','FitSystem');
save_system(model);
clear cleanup
movefile(file,target);
[~,~] = rmdir(staging);
end

function trace = addLossTotals(trace)
trace.motorLoss_W = trace.terminal_W-trace.shaftPower_W;
trace.gearLoss_W = sum(trace{:,{'mesh1_W','mesh2_W','bearing_W','churning_W'}},2);
trace.systemLoss_W = trace.motorLoss_W+trace.gearLoss_W;
end

function [comparison,fixedTrace] = feedbackComparison(plant,trace)
% The thermal networks integrate on every run. Only the named feedback changes.
fixedOil = plant;
fixedOil.c.dynamicOil = false;
fixedOil.c.referenceOil_C = plant.c.initial_C;
isolated = plant;
isolated.g.p.GcaseMotor = 0;
fixedTrace = addLossTotals(research_cycle(fixedOil,plant.initial));
fixedTrace.windingLossInput_C = repmat(dot(plant.source(:,1),plant.initial(1:plant.n)),height(fixedTrace),1);
fixedTrace.magnetLossInput_C = repmat(plant.initial(plant.pm),height(fixedTrace),1);
fixedTrace.oilLossInput_C = repmat(fixedOil.c.referenceOil_C,height(fixedTrace),1);
modes = ["fully_coupled";"fixed_oil_for_losses";"fixed_motor_for_losses";"zero_housing_heat_transfer"; ...
    "fixed_motor_and_oil_for_losses"];
variants = {trace,research_cycle(fixedOil),research_cycle(plant,plant.initial),research_cycle(isolated),fixedTrace};
plants = {plant,fixedOil,plant,isolated,fixedOil};
rows = cell(numel(modes),1);
for i = 1:numel(modes)
    run = variants{i};
    assert(isequal(run.wheelPower_W,trace.wheelPower_W));
    s = research_summary(plants{i},run);
    toWh = plant.c.h/3600;
    rows{i} = table(modes(i),s.terminal_kWh,s.motorLoss_Wh,s.gearLoss_Wh, ...
        s.hotspot_C,s.magnet_C,s.oil_C,s.bearing_C,sum(run.gearToMotor_W)*toWh,s.feasible, ...
        s.kWh_per_100km,sum(run.frictionBrake_W)*toWh, ...
        'VariableNames',{'mode','terminal_kWh','motorLoss_Wh','gearLoss_Wh', ...
        'windingPeak_C','magnetPeak_C','oilPeak_C','bearingPeak_C','netHeatGearToMotor_Wh','feasible', ...
        'kWh_per_100km','frictionBrake_Wh'});
end
comparison = vertcat(rows{:});
comparison.terminalDeltaFromCoupled_Wh = 1000*(comparison.terminal_kWh-comparison.terminal_kWh(1));
end
