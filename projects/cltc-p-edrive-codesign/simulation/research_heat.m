function [next,check] = research_heat(a,w,g,m,T)
% Equal/opposite case heat exchange, implicit motor and explicit gearbox.
j = a.n; motor = T(1:j); gear = T(j+1:end);
[rate,out] = gearbox_thermal_rate(g(6:16),gear,w(1),motor(a.case),a.g.p);
heat = a.source*m(1:6);
heat(a.case) = heat(a.case)+out(2);
b = a.c.boundary_C;
newMotor = b + a.heatSolve\(a.massStep*(motor-b)+heat);
next = [newMotor;gear+a.c.h*rate];
rejected = sum(a.K*(newMotor-b))+out(1);
stored = dot([a.capacity;a.g.p.capacity],next-T)/a.c.h;
check = [out(2);rejected;stored+rejected-sum(m(1:6))-sum(g(2:5))];
end
