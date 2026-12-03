function lut = build_traction_luts(cfg)
%BUILD_TRACTION_LUTS Generate the paper reference motor's 2-D and 3-D LUTs.
% A one-dimensional Id search plus a monotone Iq solve implements the
% maximum-torque and minimum-current problems in Eqs. (12) and (13).

if nargin == 0
    cfg = traction_parameters();
end
if isfield(cfg,'modelName') && strcmp(cfg.modelName,'traction_leaf2012')
    error('traction:NoLeafLUT','The paper motor calibration cannot generate EM61 loss or current maps.');
end
m = cfg.motor;
lut.rpm = (0:125:10000)';
lut.temperature_degC = [0 10 20 25 30:10:180]';
lut.torque_Nm = [0:2:40 45:5:120 130:10:400]';

% Fig. 11(a), sampled from the vector curves at 500 rpm intervals.
% Normalize the 25 degC low-speed ordinate to 360 Nm from Table 5.
figureSpeed = (0:500:10000)';
figure25 = [354.9 354.9 354.9 316.37 206.59 138.75 101.9 79.45 ...
    67.14 56.95 49.06 43.35 39.89 37.04 34.17 31.3 28.43 26.85 25.38 23.9 22.42]';
figure90 = [339.69 339.69 339.69 294.4 191.2 128.25 92.44 72.1 ...
    61.81 52.92 45.16 38.88 35.57 32.99 30.6 28.25 25.94 24.55 23.24 21.93 20.62]';
curveScale = m.peakTorque25_Nm / figure25(1);
figure25 = curveScale .* figure25;
figure90 = curveScale .* figure90;
figureSpeed = [figureSpeed(1:3); m.baseSpeed25_rpm; figureSpeed(4:end)];
figure25 = [figure25(1:3); figure25(3); figure25(4:end)];
figure90 = [figure90(1:3); figure90(3); figure90(4:end)];
plateau25 = interp1(figureSpeed,figure25,lut.rpm,'pchip');
slope = interp1(figureSpeed,(figure90-figure25)/65,lut.rpm,'pchip');

Imax = sqrt(2)*m.currentLimit_Arms;
Vmax = sqrt(2)*m.voltageLimit_Vrms;
x = linspace(0,Imax,611)'; % x = -id, phase peak A
maxByCurrent = sqrt(max(0,Imax^2-x.^2));
torqueFactor = 1.5*m.polePairs;
tableSize = [numel(lut.torque_Nm) numel(lut.rpm) numel(lut.temperature_degC)];
lut.maxTorque_Nm = zeros(tableSize(2:3));
lut.copper_W = zeros(tableSize);
lut.statorIron_W = zeros(tableSize);
lut.rotorIron_W = zeros(tableSize);
lut.efficiency_pct = zeros(tableSize);
lut.current_Arms = zeros(tableSize);
lut.id_Apeak = zeros(tableSize);
lut.iq_Apeak = zeros(tableSize);

for ti = 1:tableSize(3)
    Tpm = lut.temperature_degC(ti);
    d = traction_dq(-x,0,0,Tpm,m);
    saliency = m.Lq0_H*x;
    % For negative d-flux, restrict the search to the rising torque branch.
    maxBySlope = inf(size(x));
    negativeD = d < 0;
    maxBySlope(negativeD) = m.qSaturation_Apeak .* sqrt(max(0, ...
        (saliency(negativeD)./-d(negativeD)).^(2/3)-1));
    for ni = 1:tableSize(2)
        rpm = lut.rpm(ni);
        if rpm == 0
            qMax = min(maxByCurrent,maxBySlope);
            admissibleD = true(size(x));
        else
            voltageFlux = Vmax/(m.polePairs*rpm*(2*pi/60));
            admissibleD = abs(d) <= voltageFlux;
            allowedQFlux = sqrt(max(0,voltageFlux^2-d.^2));
            qVoltageLimit = allowedQFlux ./ sqrt(max(realmin, ...
                m.Lq0_H^2 - (allowedQFlux/m.qSaturation_Apeak).^2));
            qMax = min([maxByCurrent maxBySlope qVoltageLimit],[],2);
        end
        maxAtId = torqueAt(qMax,d,saliency,m.qSaturation_Apeak,torqueFactor);
        maxAtId(~admissibleD) = -inf;
        assert(any(admissibleD),'No zero-or-positive-torque current satisfies the speed and voltage limits.');
        envelope = plateau25(ni) + slope(ni)*(Tpm-25);
        lut.maxTorque_Nm(ni,ti) = max(0,min(max(maxAtId),envelope));
        target = min(lut.torque_Nm',lut.maxTorque_Nm(ni,ti));

        activeId = find(maxAtId >= min(target));
        maxAtId = maxAtId(activeId);
        s = saliency(activeId);
        fluxD = d(activeId);
        hi = repmat(qMax(activeId),1,numel(target));
        lo = zeros(size(hi));
        for step = 1:19
            mid = (lo+hi)*0.5;
            below = torqueAt(mid,fluxD,s,m.qSaturation_Apeak,torqueFactor) < target;
            lo(below) = mid(below);
            hi(~below) = mid(~below);
        end
        hi(:,target == 0) = 0;
        score = hi.^2 + x(activeId).^2;
        score(maxAtId + 1e-10 < target) = inf;
        [bestScore,best] = min(score,[],1);
        assert(all(isfinite(bestScore)),'A target torque has no feasible dq solution.');
        id = -x(activeId(best));
        iq = hi(sub2ind(size(hi),best,1:numel(target)))';
        [~,~,~,Pcu,Pst,Prt,Pmech] = traction_dq(id,iq,rpm,Tpm,m);
        shaft_W = target' .* rpm .* (2*pi/60);
        lut.copper_W(:,ni,ti) = Pcu;
        lut.statorIron_W(:,ni,ti) = Pst;
        lut.rotorIron_W(:,ni,ti) = Prt;
        lut.efficiency_pct(:,ni,ti) = 100 .* shaft_W ./ max(eps,shaft_W+Pcu+Pst+Prt+Pmech);
        lut.current_Arms(:,ni,ti) = hypot(id,iq)/sqrt(2);
        lut.id_Apeak(:,ni,ti) = id;
        lut.iq_Apeak(:,ni,ti) = iq;
    end
end
end

function torque = torqueAt(iq,d,s,qSat,factor)
torque = factor .* iq .* (d + s./sqrt(1 + (iq./qSat).^2));
end
