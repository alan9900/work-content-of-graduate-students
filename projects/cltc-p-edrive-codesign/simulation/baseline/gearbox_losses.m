function [wheelNm,midNm,loss,heat,parts,diagnostic] = gearbox_losses(motorNm,wheelRPM,T,p)
% Four gears (P1,W1,P2,W2), six gearbox bearings (A/B for each shaft).
% loss = [mesh(2); bearing(6); churn(4)] W. Signed torque is in forward-power coordinates.
rpm = abs(wheelRPM)*[prod(p.ratio);p.ratio(2);1];
w = rpm*(pi/30); sense = sign(wheelRPM);
moving = tanh(rpm/p.runInRPM);
[nuOil,rhoOil] = gearbox_viscosity(T(10),p);
tips = reshape(p.tipRadius.',4,1); radii = reshape(p.radius.',4,1);
gearW = w(p.shaftGear);
h0 = min(2*tips,max(0,p.oilLevel-p.height(p.shaftGear)+tips));
heff = h0;
for j = 1:4
    if gearW(j) > 0 && h0(j) > 0
        re = gearW(j)*radii(j)^2/(nuOil*1e-6);
        fr = gearW(j)^2*radii(j)/p.g;
        heff(j) = h0(j)*(p.fillFraction+(1-p.fillFraction)*tanh(0.2+re^0.4/fr));
    end
end
churn = p.lossScale*0.38*rhoOil*(nuOil*1e-6)^0.05*tips.^8.51.*radii.^(-5.90) ...
    .*[p.face(1);p.face(1);p.face(2);p.face(2)].^0.20.*p.radialClearance.^0.08 ...
    .*p.axialClearance.^0.34.*heff.^1.10.*gearW.^0.81*p.g^0.57;
churnShaft = [churn(1);churn(2)+churn(3);churn(4)];
tempIn = 0.5*T(10)+0.25*(T(1:2)+T(2:3));
nuBearing = gearbox_viscosity(0.5*(T(4:9)+T(10)),p);
loadTorque = [motorNm;motorNm*p.ratio(1)];
meshM = zeros(2,1); split = zeros(2,1); bearing = zeros(6,4);
shaftDrag = zeros(3,1); forceResidual = 0; gridMiss = false;
% Bearing reactions and mesh loads depend on torque after upstream drag.
% Recompute both until successive transmitted torques agree.
for it = 1:12
    [radial,axial] = supportLoads(loadTorque,p);
    bearing = bearingMoments(radial,axial,rpm,nuBearing,p).*moving(p.bearingShaft)*p.lossScale;
    totalBearing = sum(bearing,2);
    shaftDrag = churnShaft + [sum(totalBearing(1:2));sum(totalBearing(3:4));sum(totalBearing(5:6))];
    for k = 1:2
        [f,split(k),miss] = lookupMesh(abs(loadTorque(k)),rpm(k),tempIn(k),k,p);
        meshM(k) = p.lossScale*abs(loadTorque(k))*f*moving(k);
        gridMiss = gridMiss || miss;
    end
    first = motorNm-sense*shaftDrag(1);
    afterFirst = (first-sense*meshM(1))*p.ratio(1);
    second = afterFirst-sense*shaftDrag(2);
    updated = [first;second];
    forceResidual = max(abs(updated-loadTorque));
    loadTorque = updated;
    if forceResidual < 1e-7, break; end
end
midNm = loadTorque(2);  % delivered to the second pinion, after intermediate-shaft parasitics
wheelNm = (midNm-sense*meshM(2))*p.ratio(2)-sense*shaftDrag(3);
meshW = meshM.*w(1:2);
bearingW = bearing.*w(p.bearingShaft);
churnW = churn.*gearW;
parts = sum(bearingW,1)';  % rolling, sliding, oil drag, integral bearing seals
loss = [meshW;sum(bearingW,2);churnW];
heat = zeros(11,1);
heat(1:3) = [split(1)*meshW(1);(1-split(1))*meshW(1)+split(2)*meshW(2);(1-split(2))*meshW(2)];
heat(4:9) = bearingW(:,1)+bearingW(:,2)+bearingW(:,4);
heat(10) = sum(churnW)+parts(3);
diagnostic = [forceResidual;double(gridMiss);max(rpm(p.bearingShaft).*(p.bore_mm+p.od_mm)/2)];
end

function [fr,fa] = supportLoads(loadTorque,p)
% Static reactions in the plane normal to each shaft, including the bending
% moment of axial tooth force acting at the pitch radius.
F = [zeros(3,1),-p.shaftMass*p.g]; moment = F.*(0.5*p.span);
thrust = zeros(3,1); direction = [1;-1];
for k = 1:2
    e = p.line(k,:); tangent = [-e(2) e(1)];
    ft = direction(k)*loadTorque(k)/p.radius(k,1);
    pin = -abs(ft)*tan(p.alphaT(k))*e-ft*tangent;
    ax = p.hand(k)*ft*tan(p.beta(k));
    F(k,:) = F(k,:)+pin; F(k+1,:) = F(k+1,:)-pin;
    moment(k,:) = moment(k,:)+p.position(2*k-1)*pin-ax*p.radius(k,1)*e;
    moment(k+1,:) = moment(k+1,:)-p.position(2*k)*pin-ax*p.radius(k,2)*e;
    thrust(k) = thrust(k)+ax; thrust(k+1) = thrust(k+1)-ax;
end
right = -moment./p.span; left = -F-right;
fr = zeros(6,1); fa = p.axialPreload;
fr(1:2:5) = hypot(left(:,1),left(:,2)); fr(2:2:6) = hypot(right(:,1),right(:,2));
fa(p.locating) = fa(p.locating)+abs(thrust);
end

function M = bearingMoments(fr,fa,shaftRPM,nu,p)
% SKF Rolling bearings, pp. 100-112, 62-series geometry; moments returned in Nm.
d = p.bore_mm; D = p.od_mm; dm = (d+D)/2; n = shaftRPM(p.bearingShaft);
rrLoad = fr; slFactor = 3.23e-3*dm.^(-0.26).*fr.^(5/3);
for j = 1:6
    if fa(j)>0
        sn = sind(24.6*(fa(j)/p.C0_N(j))^0.24);
        rrLoad(j) = fr(j)+1.7*fa(j)/sn;
        slFactor(j) = 3.23e-3*dm(j)^(-0.145)*(fr(j)^5+36.5*dm(j)^1.5*fa(j)^4/sn)^(1/3);
    end
end
phiIn = 1./(1+1.84e-9*(n.*dm).^1.28.*nu.^0.64);
% Low-level oil-bath replenishment approximation.
phiSup = exp(-3e-8*nu.*n.*(d+D).*sqrt(3.1./(2*(D-d))));
roll = phiIn.*phiSup.*(3.9e-7*dm.^1.96.*rrLoad.^0.54).*(nu.*n).^0.6;
phiBound = exp(-2.6e-8*(n.*nu).^1.4.*dm);
slide = slFactor.*(phiBound*p.bearingBoundaryMu+(1-phiBound)*p.bearingFilmMu);
% Lowest race contact radius estimated from the bearing envelope. SKF diagram 4
% is digitized at the displayed abscissae; drag is zero for a dry race.
H = 1000*(p.oilLevel-p.height(p.bearingShaft))+(0.8*D+0.2*d)/2;
ratio = min(1.2,max(0,H./dm)); drag = zeros(6,1);
for j = 1:6
    if n(j)>0 && ratio(j)>0
        vm = interp1([0 .05 .1 .15 .2 .3 .5 .75 1 1.15 1.2], ...
            [0 .000019 .000077 .000164 .00025 .00038 .00057 .00074 .00096 .00112 .00125],ratio(j),'linear');
        theta = 2*acos(1-ratio(j)/0.6); ft = sin(min(pi,theta)/2);
        area = 0.36*dm(j)^2*(theta-sin(theta))*0.05*3.1*(D(j)+d(j))/(D(j)-d(j));
        kb = 3.1*(D(j)+d(j))/(D(j)-d(j))*1e-12;
        drag(j) = 0.4*vm*kb*dm(j)^5*n(j)^2+1.093e-7*n(j)^2*dm(j)^3 ...
            *(n(j)*dm(j)^2*ft/nu(j))^(-1.379)*area;
    end
end
M = [roll*1e-3,slide*1e-3,drag*1e-3,p.sealTorque];
end

function [f,share,miss] = lookupMesh(torque,rpm,temp,k,p)
[i,a,ot] = interval(p.torqueAxis,torque);
[j,b,on] = interval(p.rpmAxis,rpm);
[h,c,oc] = interval(p.tempAxis,temp);
miss = ot||on||oc; f = 0; share = 0;
wa = [1-a,a]; wb = [1-b,b]; wc = [1-c,c];
for u = 0:1
    for v = 0:1
        for z = 0:1
            weight = wa(u+1)*wb(v+1)*wc(z+1);
            f = f+weight*p.meshFraction(i+u,j+v,h+z,k);
            share = share+weight*p.meshShare(i+u,j+v,h+z,k);
        end
    end
end
end

function [i,f,outside] = interval(axis,x)
outside = x<axis(1)||x>axis(end);
x = max(axis(1),min(axis(end),x));
i = 1;
while i<numel(axis)-1 && x>axis(i+1), i=i+1; end
f = (x-axis(i))/(axis(i+1)-axis(i));
end
