function [fraction,pinionShare,maxResidual,iterations] = gearbox_mesh_contact(p,k,torque,rpm,inlet,nPoints)
% Evaluate entire contact paths (columns = operating points). Fractions multiply |T omega|.
% A transverse involute with normal-section line contact is used for the helical pair.
rp = p.radius(k,1); rg = p.radius(k,2); aT = p.alphaT(k); b = p.face(k);
rb = p.radius(k,:)*cos(aT);
pathEnds = sqrt(p.tipRadius(k,:).^2-rb.^2)-p.radius(k,:)*sin(aT);
lengthPath = sum(pathEnds);
basePitch = pi*p.module(k)*cos(aT)/cos(p.beta(k));
assert(lengthPath > basePitch && lengthPath < 2*basePitch,'Contact ramp requires 1 < transverse contact ratio < 2.');
s = -pathEnds(2)+((1:nPoints)'-0.5)*(lengthPath/nPoints);
ramp = min(1,min(s+pathEnds(2),pathEnds(1)-s)/(lengthPath-basePitch));
weights = ramp/sum(ramp);
r1 = rp*sin(aT)+s; r2 = rg*sin(aT)-s;
assert(all(r1>0 & r2>0),'Contact passes a base circle; check addendum/profile shift.');
betaBase = atan(tan(p.beta(k))*cos(aT));
R = (r1.*r2./(r1+r2))/cos(betaBase);
Ered = p.steelE/(2*(1-p.poisson^2)); % Hertz reduced Young modulus
Efilm = 2*Ered;                      % Dowson-Toyoda modulus convention
omega = (pi/30)*max(abs(rpm(:)'),0.1);
normalPerNm = 1/(rp*cos(p.alphaN(k))*cos(p.beta(k)));
loadLine = ramp .* (normalPerNm*max(abs(torque(:)'),0.01))/(b/cos(betaBase));
halfWidth = sqrt(4*loadLine.*R/(pi*Ered));
pressure = loadLine./(2*halfWidth);
u1 = r1.*omega; u2 = r2.*(omega/p.ratio(k));
roll = (u1+u2)/2; slide = abs(u1-u2);
[nu,rho] = gearbox_viscosity(inlet,p);
eta0 = nu*1e-6*rho;
etaInf = 6.31e-5; refPressure = 1.96e8;
alpha = p.roelandsZ*log(eta0/etaInf)/refPressure;
film = 3.06*R.*(alpha*Efilm)^0.56.*(eta0.*roll./(Efilm*R)).^0.69 ...
    .*(loadLine./(Efilm*R)).^(-0.1);
lambda = film/p.roughness;
diffusivity = p.steelK/(p.steelDensity*p.steelCp);
rFlash1 = 2/p.steelK*sqrt(diffusivity*2*halfWidth./(pi*u1));
rFlash2 = 2/p.steelK*sqrt(diffusivity*2*halfWidth./(pi*u2));
toPinion = rFlash2./(rFlash1+rFlash2);
rContact = rFlash1.*toPinion+film/(8*p.oilK);
low = inlet+zeros(size(pressure));
high = inlet+max(p.muBoundary,p.shearLimitSlope)*pressure.*slide.*rContact;
% Bound the flash solution by zero dissipation and the maximum possible traction.
% A bracket stays stable even at the cold, high-load edge of the table.
tFilm = (low+high)/2; maxResidual = Inf;
for iterations = 1:65
    [nu,rho] = gearbox_viscosity(tFilm,p);
    etaAtmos = 1e-6*nu.*rho;
    etaContact = etaInf.*exp(log(etaAtmos/etaInf).*(1+pressure/refPressure).^p.roelandsZ);
    shear = min(p.eyringPa*asinh(etaContact.*slide./(p.eyringPa*film)), ...
        p.shearLimitSlope*pressure);
    muFluid = shear./pressure;
    mu = muFluid+(p.muBoundary-muFluid)./(1+lambda).^2;
    nearPitch = slide./roll < 0.001;
    mu(nearPitch) = muFluid(nearPitch);
    predicted = inlet+mu.*pressure.*slide.*rContact;
    maxResidual = max(abs(predicted-tFilm),[],'all');
    if maxResidual < 0.04, break; end
    increase = predicted>tFilm;
    low(increase) = tFilm(increase); high(~increase) = tFilm(~increase);
    tFilm = (low+high)/2;
end
assert(maxResidual < 0.04,'Contact flash temperature did not converge.');
% ds runs uniformly; weights normalize the simultaneously loaded contact pairs.
work = weights.*mu.*abs(r1-r2/p.ratio(k))*normalPerNm;
fraction = sum(work,1);
pinionShare = sum(work.*toPinion,1)./fraction;
end
