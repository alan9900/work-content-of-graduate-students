function report = verify_em61_temperature_maps(referenceMap, previousMap, stagedMap)
% Opt-in paired 25/65 C complete-cycle comparison. Does not write archive files.
% One common map = legacy candidate geometry scaling still active.
% Supply both candidate maps to evaluate without rescaling their lookup losses.
arguments
    referenceMap (1,1) string
    previousMap (1,1) string = ""
    stagedMap (1,1) string = ""
end
root = research_setup;
assert(isfile(referenceMap),'Supply a packed EM61 reference map.');
exact = strlength(previousMap)>0 || strlength(stagedMap)>0;
if exact
    assert(isfile(previousMap) && isfile(stagedMap), ...
        'Supply packed maps for both candidates when using exact geometry.');
end
ref = readtable(fullfile(root,'results','NSGA2_staged','comparison.csv'),'TextType','string');
xp = ref{ref.design=="previous",{'stack_mm','gap_mm','stage1WheelTeeth','gearScale'}};
s = load(fullfile(root,'results','NSGA2_staged','selected_design.mat'));
titles = ["previous","staged"];
designs = {xp,s.researchDesign};
configs = {research_inputs(),s.researchConfig};
maps = [referenceMap,referenceMap];
if exact, maps = [previousMap,stagedMap]; end
results = cell(2,2);
for i = 1:2
    for j = 1:2
        c = configs{j};
        temp = 25 + 40*(i-1);
        c.initial_C = temp;
        c.boundary_C = temp;
        c.referenceOil_C = temp;
        c.dynamicOil = true;
        for k = 1:2
            if k==2
                c.motorTemperatureMapFile = maps(j);
                c.motorTemperatureMapExact = exact;
            end
            a = research_prepare(c,designs{j});
            a.g.p.ambient_C = temp;
            t = research_cycle(a);
            q = research_summary(a,t);
            if k==1, old=t; end
            assert(isequal(old.wheelPower_W,t.wheelPower_W),'Wheel tasks differ.');
            data(k,:) = [q.terminal_kWh,q.motorLoss_Wh,q.gearLoss_Wh, ...
                q.invalidSamples,double(q.feasible),q.maxHeatResidual_W,q.maxDriveResidual_W]; %#ok<AGROW>
        end
        results{i,j} = table(temp,titles(j),exact,data(1,1),data(2,1), ...
            1000*(data(2,1)-data(1,1)),data(2,2),data(2,3),data(2,4), ...
            logical(data(2,5)),data(2,6),data(2,7), ...
            'VariableNames',{'temperature_C','design','exactLookupGeometry','old_kWh', ...
            'new_kWh','newMinusOld_Wh','newMotorLoss_Wh','newGearLoss_Wh', ...
            'newInvalidSamples','newFeasible','newHeatResidual_W','newDriveResidual_W'});
    end
end
cases = vertcat(results{:});
rank = cell(2,1);
for i = 1:2
    temp = 25 + 40*(i-1);
    p = cases(cases.temperature_C==temp & cases.design=="previous",:);
    s = cases(cases.temperature_C==temp & cases.design=="staged",:);
    oldGap = 1000*(s.old_kWh-p.old_kWh);
    newGap = 1000*(s.new_kWh-p.new_kWh);
    bothFeasible = p.newFeasible && s.newFeasible;
    rank{i} = table(temp,oldGap,newGap,bothFeasible, ...
        bothFeasible && sign(oldGap)~=sign(newGap), ...
        'VariableNames',{'temperature_C','oldStagedMinusPrevious_Wh', ...
        'newStagedMinusPrevious_Wh','newBothFeasible','signChangedWhenFeasible'});
end
report = struct('cases',cases,'ranking',vertcat(rank{:}));
disp(report.cases); disp(report.ranking);
end
