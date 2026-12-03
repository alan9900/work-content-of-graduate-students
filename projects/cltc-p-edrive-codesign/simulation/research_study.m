function [designs,validation,sensitivity] = research_study(c)
% Full-cycle factorial screen, quadratic response surfaces and direct reevaluation.
z = -1:1;
[A,B,C,D] = ndgrid(z,z,z,c.gearScales);
X = [c.x0(1:3)+[A(:),B(:),C(:)].*c.delta,D(:)];
designs = evaluate(c,X);
obj = {'systemMass_kg','terminal_kWh','meanTorque_Nm','ripple_pct','emScore'};
features = @(x) terms((x(:,1:3)-c.x0(1:3))./c.delta,x(:,4),c.gearScales);
F = features(X);
validation = table; sensitivity = table; added = zeros(0,4);
for mode = [false true]
    d = designs(designs.dynamicOil==mode,:);
    holdout = mod((1:height(d))',5)==0;
    assert(rank(F(~holdout,:))==size(F,2));
    Y = d{:,obj};
    coeff = F(~holdout,:)\Y(~holdout,:);
    err = F(holdout,:)*coeff-Y(holdout,:);
    stats = table(repmat(mode,numel(obj),1),string(obj(:)),sqrt(mean(err.^2,1))', ...
        max(abs(err),[],1)','VariableNames',{'dynamicOil','metric','holdoutRMSE','holdoutMaxAbs'});
    validation = [validation;stats]; %#ok<AGROW>
    % Direct central differences across the DOE range at the original geometry.
    for k = 1:4
        lo = c.x0; hi = c.x0;
        if k<=3
            lo(k)=lo(k)-c.delta(k); hi(k)=hi(k)+c.delta(k);
        else
            lo(k)=min(c.gearScales); hi(k)=max(c.gearScales);
        end
        diffY = (Y(ismember(X,hi,'rows'),:)-Y(ismember(X,lo,'rows'),:))/(hi(k)-lo(k));
        names = ["stack_mm","gap_mm","stage1WheelTeeth","gearScale"];
        row = [table(mode,names(k),'VariableNames',{'dynamicOil','input'}),array2table(diffY,'VariableNames',obj)];
        sensitivity = [sensitivity;row]; %#ok<AGROW>
    end
    [A,B,C,D] = ndgrid(-1:.5:1,-1:.5:1,z,c.gearScales);
    pool = [c.x0(1:3)+[A(:),B(:),C(:)].*c.delta,D(:)];
    pool = setdiff(pool,X,'rows','stable');
    prediction = array2table(features(pool)*coeff,'VariableNames',obj);
    predictedObjectives = research_objectives(prediction);
    front = nondominated(predictedObjectives);
    pool = pool(front,:); predictedObjectives = predictedObjectives(front,:);
    if ~isempty(pool)
        % Four proposals per oil mode: objective extremes and equal-weight compromise.
        scaled = (predictedObjectives-min(predictedObjectives))./max(range(predictedObjectives),eps);
        [~,idx] = min([scaled,sum(scaled,2)],[],1);
        added = [added;pool(unique(idx),:)]; %#ok<AGROW>
        % Also search each size family to allow for active strength constraints.
        for sizeFactor = c.gearScales
            subset = find(pool(:,4)==sizeFactor);
            if ~isempty(subset)
                [~,best] = min(sum(scaled(subset,:),2));
                added = [added;pool(subset(best),:)]; %#ok<AGROW>
            end
        end
    end
end
if ~isempty(added)
    extra = evaluate(c,unique(added,'rows','stable'));
    extra.stage(:) = "surrogate_recheck";
    designs = [designs;extra];
end
designs.pareto = false(height(designs),1);
designs.paretoNoThermal = false(height(designs),1);
designs.paretoFourMetrics = false(height(designs),1);
for mode = [false true]
    other = designs.dynamicOil==mode & designs.vehicleOK & designs.strengthOK & designs.electricalOK;
    valid = find(other & designs.thermalOK);
    four = designs{valid,{'systemMass_kg','terminal_kWh','meanTorque_Nm','ripple_pct'}};
    four(:,3) = -four(:,3);
    designs.paretoFourMetrics(valid(nondominated(four))) = true;
    for thermal = [false true]
        ids = find(other & (~thermal | designs.thermalOK));
        front = nondominated(research_objectives(designs(ids,:)));
        if thermal, designs.pareto(ids(front)) = true;
        else, designs.paretoNoThermal(ids(front)) = true; end
    end
end
end

function d = evaluate(c,X)
rows = cell(2*size(X,1),1);
for i = 1:size(X,1)
    a = research_prepare(c,X(i,:));
    for mode = [false true]
        a.c.dynamicOil = mode;
        s = research_summary(a,research_cycle(a));
        s.dynamicOil = mode; s.stage = "factorial";
        rows{2*i-1+mode} = s;
    end
    if mod(i,9)==0, fprintf('Completed %d/%d paired designs\n',i,size(X,1)); end
end
d = vertcat(rows{:});
end

function F = terms(x,s,levels)
% Binary family indicator has no identifiable quadratic term.
q = (s-min(levels))/range(levels);
F = [ones(size(q)),x,q,x.^2,x(:,1).*x(:,2),x(:,1).*x(:,3), ...
    x(:,2).*x(:,3),q.*x];
end

function front = nondominated(y)
front = true(size(y,1),1);
for i = 1:size(y,1)
    front(i) = ~any(all(y<=y(i,:),2) & any(y<y(i,:),2));
end
end
