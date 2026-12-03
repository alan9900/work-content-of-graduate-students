function w = research_wheel(a,u)
% Mid-interval longitudinal inverse dynamics: fixed CLTC-P speed and payload.
v = a.v; speed = u(1);
force = v.mass_kg*(u(2)+v.gravity_ms2*(sind(v.grade_deg)+ ...
    (speed>0)*v.rollingCoeff*cosd(v.grade_deg))) + ...
    .5*v.airDensity_kgm3*v.frontArea_m2*v.dragCoeff*speed^2;
wheelRPM = speed/v.wheelRadius_m*30/pi;
w = [wheelRPM; force*v.wheelRadius_m; wheelRPM*a.ratio; speed];
end
