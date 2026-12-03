function [rate,boundary] = gearbox_thermal_rate(heat,T,wheelRPM,motorCase_C,p)
% Eleven dynamic nodes, positive boundary flow leaves the gearbox.
rpm = abs(wheelRPM)*[prod(p.ratio);p.ratio(2);1]; local = p.bearingShaft;
toBearing = p.GshaftBearing.*(T(local)-T(4:9));
bearingCase = p.GbearingCase.*(T(4:9)-T(11));
bearingOil = p.GbearingOil.*(T(4:9)-T(10));
gearOil = (p.GgearOilStill+p.GgearOilSplash.*(rpm/1000).^0.65).*(T(1:3)-T(10));
oilCase = (p.GoilCase(1)+p.GoilCase(2)*(rpm(3)/1000)^0.6)*(T(10)-T(11));
v = rpm(3)*pi/30*p.wheelRadius;
caseAir = (p.GcaseAir(1)+p.GcaseAir(2)*(v/20)^0.65)*(T(11)-p.ambient_C);
caseMotor = p.GcaseMotor*(T(11)-motorCase_C);
net = heat;
net(1:3) = net(1:3)-gearOil-[sum(toBearing(1:2));sum(toBearing(3:4));sum(toBearing(5:6))];
net(4:9) = net(4:9)+toBearing-bearingCase-bearingOil;
net(10) = net(10)+sum(gearOil)+sum(bearingOil)-oilCase;
net(11) = net(11)+sum(bearingCase)+oilCase-caseAir-caseMotor;
rate = net./p.capacity;
boundary = [caseAir;caseMotor];
end
