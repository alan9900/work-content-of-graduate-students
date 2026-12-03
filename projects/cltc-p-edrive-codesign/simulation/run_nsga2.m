function run_nsga2(mode)
% Constrained, elitist NSGA-II with discrete physical coordinates and a common full-cycle evaluator.
if nargin==0, mode="uniform"; end
mode=string(mode); assert(any(mode==["uniform","staged"]));
root = research_setup;
folder = fullfile(root,'results','NSGA2');
if mode=="staged", folder=fullfile(root,'results','NSGA2_staged'); end
if ~isfolder(folder), mkdir(folder); end
c = research_inputs; assert(c.dynamicOil && c.h==1);
refFile = readtable(fullfile(root,'results','oil_mode_reassessment.csv'));
ref = refFile(refFile.dynamicOil==1 & refFile.selectedUnderDynamicOil==1,:);
vars = {'stack_mm','gap_mm','stage1WheelTeeth','gearScale'};
obj = {'systemMass_kg','terminal_kWh','emScore'};
assert(height(ref)==1);
xPrev = ref{1,vars};
aBase = research_prepare(c,c.x0); tb = research_cycle(aBase); base = research_summary(aBase,tb);
aPrev = research_prepare(c,xPrev); tp = research_cycle(aPrev); prev = research_summary(aPrev,tp);
referenceChecks = {'systemMass_kg','terminal_kWh','meanTorque_Nm','ripple_pct'};
assert(max(abs(ref{1,referenceChecks}-prev{1,referenceChecks}))<1e-7, ...
    'Previous model or reference changed. Review before comparing.');
baseObjectives = research_objectives(base);
previousObjectives = research_objectives(prev);
levels = {148:2:168, (96:2:116)/100, [24 26 28 30 31 32], [1.30 1.31 1.32 1.33 1.34 1.35]};
catalog=table; start=xPrev;
if mode=="staged"
    catalog=readtable(fullfile(root,'inputs','nsga2_gear_catalog.csv'));
    levels={144:2:164,(96:2:122)/100,[0;catalog.gearID]',1};
    start=[xPrev(1:2) 0 1];
end
hi = cellfun(@numel,levels);
N = 24; generations = 15; seeds = [2401 2402 2403];
% Lower bound from wheel torque and second-stage tooth-root stress.
p = aBase.g.p;
baseSection_mm2 = (1000*p.face(2))*(1000*p.module(2));
sLower = (c.loadFactor*max(tb.wheelDemand_Nm)/(p.radius(2,2)* ...
    baseSection_mm2*c.lewisFactor*c.bendingAllow_MPa))^(1/3);
if mode=="uniform"
    aLight = research_prepare(c,[min(levels{1}) 1 min(levels{3}) sLower]);
    massLower = aLight.motorMass+aLight.gearMass;
    writetable(table(sLower,massLower,base.systemMass_kg,'VariableNames', ...
        {'necessaryGearScale','massLowerBound_kg','originalMass_kg'}),fullfile(folder,'bound.csv'));
end

% Cache by lattice index. Full traces are retained only for reference/selected designs.
cache = zeros(hi); rows = cell(prod(hi),1); nEval = 0;
history = zeros(numel(seeds)*generations,7); histRow = 0;
for run = 1:numel(seeds)
    rng(seeds(run),'twister');
    X = 1+floor(rand(N,4).*hi);
    X(1,:) = cellfun(@(v,q)find(abs(v-q)<1e-8,1),levels,num2cell(start));
    ids = evaluate(X);
    for gen = 1:generations
        [F,V] = values(ids);
        [rank,crowd] = orderNSGA(F,V);
        children = zeros(N,4);
        for k = 1:2:N
            a = X(tournament(rank,crowd),:); b = X(tournament(rank,crowd),:);
            if rand<.9
                swap = rand(1,4)<.5; tmp = a(swap); a(swap)=b(swap); b(swap)=tmp;
            end
            children(k,:) = mutate(a,hi); children(k+1,:) = mutate(b,hi);
        end
        next = [X;children]; nextIds = [ids;evaluate(children)];
        [F,V] = values(nextIds);
        [rank,crowd] = orderNSGA(F,V);
        % Break ties in random order and prefer distinct physical designs.
        [~,order] = sortrows([rank,-crowd,rand(size(rank))]);
        [~,first] = unique(nextIds(order),'stable');
        chosen = order(first);
        if numel(chosen)<N
            redundant = setdiff(order,chosen,'stable');
            chosen = [chosen;redundant(1:N-numel(chosen))];
        end
        chosen = chosen(1:N); X = next(chosen,:); ids = nextIds(chosen);
        valid = V(chosen)==0; popF=F(chosen,:);
        best = NaN(1,3);
        if any(valid)
            best = min(popF(valid,:),[],1);
            best(3) = -best(3); % Save the physical score in the run history.
        end
        histRow = histRow+1;
        history(histRow,:) = [seeds(run),gen,nEval,nnz(valid),best];
        if mod(gen,5)==0, fprintf('NSGA-II seed %d generation %d/%d, %d unique cycles\n',seeds(run),gen,generations,nEval); end
    end
end
pool = vertcat(rows{1:nEval});
Y = research_objectives(pool); ok = find(pool.feasible);
assert(~isempty(ok),'No feasible NSGA-II design.');
[r,~] = orderNSGA(Y(ok,:),zeros(numel(ok),1));
front = ok(r==1);
gain = relativeImprovement(Y,previousObjectives);
pool.pareto = false(nEval,1); pool.pareto(front)=true;
pool.tripleGain = pool.feasible & all(gain>1e-9,2);
gainBase = relativeImprovement(Y,baseObjectives);
pool.tripleVsOriginal=pool.feasible & all(gainBase>1e-9,2);
pool.tripleVsBoth=pool.tripleGain & pool.tripleVsOriginal;
pool.massGain_pct=100*gain(:,1); pool.energyGain_pct=100*gain(:,2); pool.emGain_pct=100*gain(:,3);
writetable(pool,fullfile(folder,'evaluations.csv'));
writetable(pool(front,:),fullfile(folder,'pareto.csv'));
writetable(array2table(history,'VariableNames',{'seed','generation','cumulativeUnique','feasibleInPopulation', ...
    'bestMass_kg','bestEnergy_kWh','bestEMScore'}),fullfile(folder,'history.csv'));
subset = front(pool.tripleGain(front));
selectionReference="previous";
if mode=="staged" && any(pool.tripleVsOriginal(front))
    if any(pool.tripleVsBoth(front))
        subset=front(pool.tripleVsBoth(front)); selectionReference="both";
        gain=relativeImprovement(Y,min([baseObjectives;previousObjectives],[],1));
    else
        subset=front(pool.tripleVsOriginal(front)); selectionReference="original"; gain=gainBase;
    end
end
assert(~isempty(subset),'No strict triple improvement among feasible archived designs.');
% Prefer improvements in both electromagnetic components whenever available.
components = pool.meanTorque_Nm(subset)>prev.meanTorque_Nm & pool.ripple_pct(subset)<prev.ripple_pct;
if any(components), subset=subset(components); end
normalized = gain(subset,:)./max(gain(subset,:),[],1);
[~,order] = sortrows([-min(normalized,[],2),-mean(normalized,2),pool.terminal_kWh(subset)]);
idx = subset(order(1)); selected = pool(idx,:); x = selected{1,vars};
cc=c;
if mode=="staged"
    [cc,x]=nsga2_configuration(c,[x(1:2),selected.gearID,1],catalog,xPrev);
end
comparison = [base;prev;selected(:,base.Properties.VariableNames)];
comparison = addvars(comparison,["original";"previous";"nsga2"],'Before',1,'NewVariableNames','design');
a = research_prepare(cc,x); trace = research_cycle(a);
model='cltcp_codesign'; wasOpen=bdIsLoaded(model);
if ~wasOpen, load_system(fullfile(root,[model '.slx'])); end
ws=get_param(model,'ModelWorkspace');
hadX=ws.hasVariable('researchDesign'); hadC=ws.hasVariable('researchConfig');
oldX=[]; oldC=[];
if hadX, oldX=ws.getVariable('researchDesign'); end
if hadC, oldC=ws.getVariable('researchConfig'); end
restore=onCleanup(@()restoreModel(model,wasOpen,ws,hadX,oldX,hadC,oldC)); %#ok<NASGU>
ws.assignin('researchConfig',cc); ws.assignin('researchDesign',x);
out=sim(model);
simError=max(abs(out.researchTrace-trace{:,2:end}),[],'all'); assert(simError<1e-6);
writetable(trace,fullfile(folder,'selected_cycle.csv'));
writetable(comparison,fullfile(folder,'comparison.csv'));
designs=[c.x0;xPrev;x]; configs={c,c,cc}; fineRows=cell(3,1);
for k=1:3
    fine=configs{k}; fine.h=.5;
    af=research_prepare(fine,designs(k,:)); fineRows{k}=research_summary(af,research_cycle(af));
end
fineTable=vertcat(fineRows{:});
fineTable.design=["original";"previous";"nsga2"];
fineObjectives = research_objectives(fineTable);
target=fineObjectives(2,:);
if selectionReference=="both", target=min(fineObjectives(1:2,:),[],1); end
if selectionReference=="original", target=fineObjectives(1,:); end
fineGain = relativeImprovement(fineObjectives(3,:),target);
assert(fineTable.feasible(3) && all(fineGain>0),'Refinement changed the improvement or feasibility.');
writetable(fineTable,fullfile(folder,'half_step.csv'));
check=table(nEval,numel(front),nnz(pool.tripleGain),numel(subset),simError, ...
    min(fineGain)*100,'VariableNames',{'uniqueDesigns','paretoDesigns','tripleGainDesigns', ...
    'compromiseCandidates','simulinkMaxAbsDifference','minFineGain_pct'});
check.selectionReference=selectionReference;
check.tripleVsOriginal=nnz(pool.tripleVsOriginal); check.tripleVsBoth=nnz(pool.tripleVsBoth);
writetable(check,fullfile(folder,'verification.csv'));
researchConfig=cc; researchDesign=x; %#ok<NASGU>
save(fullfile(folder,'selected_design.mat'),'researchConfig','researchDesign');
disp(comparison(:,[{'design'},vars,obj,{'meanTorque_Nm','ripple_pct','feasible'}])); disp(check);

    function ids = evaluate(genes)
        ids = zeros(size(genes,1),1);
        for j=1:size(genes,1)
            g = num2cell(genes(j,:)); address = sub2ind(hi,g{:});
            if cache(address)==0
                design=cellfun(@(v,i)v(i),levels,g);
                [cf,physical]=nsga2_configuration(c,design,catalog,xPrev);
                plant=research_prepare(cf,physical);
                s=research_summary(plant,research_cycle(plant));
                if mode=="staged", s.gearID=design(3); end
                nEval=nEval+1; rows{nEval}=s; cache(address)=nEval;
            end
            ids(j)=cache(address);
        end
    end
    function [F,V]=values(index)
        tab=vertcat(rows{index}); F=research_objectives(tab);
        violation = [tab.bending_MPa/c.bendingAllow_MPa-1, tab.contact_MPa/c.contactAllow_MPa-1, ...
            tab.invalidSamples/height(tb),-tab.minTorqueMargin_Nm/c.base.motor.peakTorque_Nm, ...
            tab.maxCurrent_Arms/c.currentLimit_Arms-1,tab.maxLineVoltage_Vpk/c.base.motor.referencePoint.dcLink_V-1, ...
            tab.ripple_pct/c.rippleLimit_pct-1,tab.hotspot_C/c.windingLimit_C-1,tab.magnet_C/c.magnetLimit_C-1, ...
            tab.oil_C/c.oilLimit_C-1,tab.bearing_C/c.bearingLimit_C-1,tab.gearCase_C/c.caseLimit_C-1, ...
            1-tab.kinematicSpeed_kph/c.minimumSpeed_kph,-tab.speedPowerMargin_kW/(c.base.motor.peakPower_W/1000), ...
            -tab.gradeForceMargin_N/(aBase.v.mass_kg*aBase.v.gravity_ms2)];
        V=sum(max(0,violation),2); V(tab.feasible)=0; assert(all(V(~tab.feasible)>0));
    end
end

function gain = relativeImprovement(objectives,reference)
gain = (reference-objectives)./abs(reference);
end

function x=mutate(x,hi)
for k=1:numel(x)
    if rand<1/numel(x)
        if rand<.5, x(k)=randi(hi(k));
        else, x(k)=min(hi(k),max(1,x(k)+2*(rand<.5)-1)); end
    end
end
end

function i=tournament(rank,crowd)
p=randperm(numel(rank),2); i=p(1); j=p(2);
if rank(j)<rank(i) || (rank(j)==rank(i) && crowd(j)>crowd(i)), i=j; end
end

function [rank,crowd]=orderNSGA(F,V)
% Constraint domination, non-dominated sorting, objective-space crowding distance.
n=size(F,1); dominates=false(n);
for k=1:n
    dominates(k,:)=(V(k)<V | (V==0 & V(k)==0 & all(F(k,:)<=F,2) & any(F(k,:)<F,2)))';
end
incoming=sum(dominates,1)'; rank=zeros(n,1); crowd=zeros(n,1); level=0;
while any(rank==0)
    front=find(rank==0 & incoming==0); assert(~isempty(front)); level=level+1; rank(front)=level;
    for col=1:size(F,2)
        [s,perm]=sort(F(front,col)); span=s(end)-s(1);
        if span<=0, continue; end
        idx=front(perm); crowd(idx([1 end]))=Inf;
        crowd(idx(2:end-1))=crowd(idx(2:end-1))+(s(3:end)-s(1:end-2))/span;
    end
    incoming=incoming-sum(dominates(front,:),1)';
end
end

function restoreModel(model,wasOpen,ws,hadX,oldX,hadC,oldC)
if ~wasOpen, close_system(model,0); return; end
if hadX, ws.assignin('researchDesign',oldX); else, ws.evalin('clear researchDesign'); end
if hadC, ws.assignin('researchConfig',oldC); else, ws.evalin('clear researchConfig'); end
end
