function m = research_motor(a,w,g,T)
% Field/torque similarity about the reference EM61. The map includes weak field.
% Scale lookup speed with flux linkage to preserve back-EMF at comparable current.
rpm = w(3); pm = T(a.pm);
mapRPM = rpm*a.torqueScale;
queryTorque = g(1)/a.torqueScale;
% High-speed geometry cases beyond the solved EM map are flagged. Edge values
% are used only to finish those traces, which cannot enter the feasible set.
axes = a.motorMap.GridVectors;
query = [queryTorque,mapRPM,pm];
lo = cellfun(@min,axes); hi = cellfun(@max,axes);
inside = all(query>=lo-1e-8 & query<=hi+1e-8);
q = min(hi,max(lo,query));
value = reshape(a.motorMap(q(1),q(2),q(3)),[],1);
valid = inside && value(9)>=1-1e-10;
alpha = a.e.copperTemperatureCoefficient_per_K;
tw = dot(a.source(:,1),T(1:a.n));
rRatio = (1+alpha*(tw-20))/(1+alpha*(a.e.windingReference_degC-20));
value(1) = value(1)*rRatio*(a.c.endCopperFraction+(1-a.c.endCopperFraction)*a.lengthRatio);
% Effective reference frequency was changed for voltage similarity. Convert iron
% and magnet losses back to actual frequency using provisional loss exponents.
value(2:5) = value(2:5)*a.lengthRatio*a.fluxRatio^2/a.torqueScale^1.5;
value(6) = value(6)*a.lengthRatio*a.fluxRatio^2/a.torqueScale^2;
cap = min(a.maxTorque(q(2),q(3))*a.torqueScale, ...
    a.c.base.motor.peakPower_W/max(rpm*pi/30,eps));
m = [value(1:8);cap-g(1);double(valid)];
end
