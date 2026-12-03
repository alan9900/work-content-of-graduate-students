function verify_nsga2_candidates
% Numerical and boundary-condition tests of the two original references and
% each selected search result. The detailed checks bypass the outer gearbox drag LUT.
root=research_setup; c=research_inputs;
folder=fullfile(root,'results','NSGA2_verification');
if ~isfolder(folder), mkdir(folder); end
labels=["original","previous","uniform","staged"];
for j=1:4
    cfg=c;
    switch labels(j)
        case "original", x=c.x0;
        case {"previous","uniform"}
            file=fullfile(root,'results','NSGA2','comparison.csv');
            tab=readtable(file,'TextType','string'); design="nsga2";
            if labels(j)=="previous", design="previous"; end
            x=tab{tab.design==design,{'stack_mm','gap_mm','stage1WheelTeeth','gearScale'}};
        case "staged"
            saved=load(fullfile(root,'results','NSGA2_staged','selected_design.mat'));
            x=saved.researchDesign; cfg=saved.researchConfig;
    end
    a=research_prepare(cfg,x);
    modes=["cold_dynamic","cold_fixed","hot_dynamic","hot_fixed","native_oil","native_local"];
    for k=1:numel(modes)
        test=a; mode=modes(k);
        if startsWith(mode,"hot")
            test.c.initial_C=65; test.c.boundary_C=65; test.c.referenceOil_C=65;
            test.g.p.ambient_C=65; test.initial(:)=65;
        end
        test.c.dynamicOil=~endsWith(mode,"fixed");
        if startsWith(mode,"native")
            t=detailed(test,mode=="native_local");
        else
            t=research_cycle(test);
        end
        s=research_summary(test,t); s.design=labels(j); s.mode=mode;
        s.mesh1_Wh=sum(t.mesh1_W)/3600; s.mesh2_Wh=sum(t.mesh2_W)/3600;
        s.bearing_Wh=sum(t.bearing_W)/3600; s.churning_Wh=sum(t.churning_W)/3600;
        s.copper_Wh=sum(t.copper_W)/3600;
        s.statorIron_Wh=sum(t.statorYoke_W+t.statorTooth_W)/3600;
        s.rotorIron_Wh=sum(t.rotorYoke_W+t.rotorPole_W)/3600;
        s.magnet_Wh=sum(t.magnet_W)/3600;
        s.frictionBrake_Wh=sum(t.frictionBrake_W)/3600;
        if j==1 && k==1, results=s; else, results=[results;s]; end %#ok<AGROW>
    end
    fprintf('Detailed and temperature checks complete: %s\n',labels(j));
end
writetable(results,fullfile(folder,'boundary_and_loss_checks.csv'));
catalog=readtable(fullfile(root,'inputs','nsga2_gear_catalog.csv'));
archive=readtable(fullfile(root,'results','NSGA2_staged','evaluations.csv'));
screen=archive(logical(archive.tripleVsBoth),:);
refs=results(ismember(results.design,["original","previous"]) & results.mode=="hot_dynamic",:);
targets=min(research_objectives(refs),[],1);
screen.hotEnergy_kWh=zeros(height(screen),1); screen.hotTriple=false(height(screen),1);
prev=readtable(fullfile(root,'results','NSGA2_staged','comparison.csv'),'TextType','string');
xp=prev{prev.design=="previous",{'stack_mm','gap_mm','stage1WheelTeeth','gearScale'}};
for k=1:height(screen)
    row=screen(k,:);
    [cfg,x]=nsga2_configuration(c,[row.stack_mm row.gap_mm row.gearID 1],catalog,xp);
    a=research_prepare(cfg,x);
    a.c.initial_C=65; a.c.boundary_C=65; a.g.p.ambient_C=65; a.initial(:)=65;
    hot=research_summary(a,research_cycle(a));
    screen.hotEnergy_kWh(k)=hot.terminal_kWh;
    screen.hotTriple(k)=hot.feasible && all(research_objectives(hot)<targets);
end
writetable(screen,fullfile(folder,'cold_winners_hot_recheck.csv'));

% Cross the two selected motor geometries with the two reducer geometries.
% Each combination uses exactly the same 25 C wheel-end duty and constraints.
stage=load(fullfile(root,'results','NSGA2_staged','selected_design.mat'));
motors=[xp(1:2);stage.researchDesign(1:2)];
ids=[0 stage.researchConfig.catalogGearID];
names=["previous","staged"];
crossed=cell(2,2);
for i=1:2
    for j=1:2
        [cfg,x]=nsga2_configuration(c,[motors(i,:),ids(j),1],catalog,xp);
        a=research_prepare(cfg,x);
        s=research_summary(a,research_cycle(a));
        s.motor=names(i); s.reducer=names(j);
        crossed{i,j}=s;
    end
end
writetable(vertcat(crossed{:}),fullfile(folder,'motor_reducer_cross.csv'));

% Recheck the earlier staged candidate in the motor range shared by both searches.
sharedChoice = [148 1.14 12 1];
[cfg,x] = nsga2_configuration(c,sharedChoice,catalog,xp);
a = research_prepare(cfg,x);
shared = research_summary(a,research_cycle(a));
shared.gearID = sharedChoice(3);
coldReferences = results(ismember(results.design,["original","previous"]) & results.mode=="cold_dynamic",:);
shared.tripleVsBoth = shared.feasible && all(research_objectives(shared)<min(research_objectives(coldReferences),[],1));
writetable(shared,fullfile(folder,'shared_motor_range_check.csv'));
end

function t=detailed(a,useLocal)
T=a.initial; names=research_columns; Y=zeros(numel(a.t),numel(names));
for i=1:numel(a.t)
    w=research_wheel(a,a.duty(i,:)); G=T(a.n+1:end);
    if ~useLocal, G(:)=G(10); end
    tau=max(0,w(2)/a.ratio);
    for j=1:16
        [wheel,~,loss,heat,~,diag]=gearbox_losses(tau,w(1),G,a.g.p);
        updated=max(0,tau+(w(2)-wheel)/a.ratio);
        if abs(updated-tau)<1e-9, break; end
        tau=updated;
    end
    if j==16
        wheel0=gearbox_losses(0,w(1),G,a.g.p);
        if wheel0>=w(2), tau=0;
        else
            residual=@(q)gearbox_losses(q,w(1),G,a.g.p)-w(2);
            tau=fzero(residual,[0,max(5,w(2)/a.ratio+50)]);
        end
        [wheel,~,loss,heat,~,diag]=gearbox_losses(tau,w(1),G,a.g.p);
    end
    assert(diag(2)==0,'Contact map exceeded at t=%g rpm=%g torque=%g temperatures=[%g,%g].', ...
        a.t(i),w(3),tau,min(G),max(G));
    assert(tau==0 || abs(wheel-w(2))<1e-5,'Detailed inverse torque error at t=%g: %.8g Nm.',a.t(i),wheel-w(2));
    g=[tau;loss(1:2);sum(loss(3:8));sum(loss(9:12));heat;max(0,(wheel-w(2))*w(1)*pi/30)];
    m=research_motor(a,w,g,T); [T,bal]=research_heat(a,w,g,m,T);
    Y(i,:)=research_record(a,w,g,m,T,bal)';
end
t=array2table(Y,'VariableNames',names);
t=addvars(t,a.t+a.c.h,'Before',1,'NewVariableNames','intervalEnd_s');
end
