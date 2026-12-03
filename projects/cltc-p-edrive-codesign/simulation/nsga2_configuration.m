function [c,x]=nsga2_configuration(c,choice,catalog,previous)
% Decode a gear catalogue entry to the EXISTING model's reducer inputs.
% Case, oil volume, bearing/shaft placement and face width scale by the existing rule.
if isempty(catalog), x=choice; return; end
id=choice(3);
if id==0, x=[choice(1:2) previous(3:4)]; return; end
g=catalog(catalog.gearID==id,:); assert(height(g)==1);
s=g.housingScale;
r=c.base.vehicle.reducer;
r.drivingTeeth=[g.z1 g.z3]; r.drivenTeeth=[g.z2 g.z4];
r.normalModule_mm=[g.mn1_mm g.mn2_mm]/s; % research_gear applies s once
r.helixAngle_deg=[g.beta1_deg g.beta2_deg];
r.normalPressureAngle_deg=[g.alpha1_deg g.alpha2_deg];
c.base.vehicle.reducer=r; c.catalogGearID=id;
x=[choice(1:2),g.z2,s];
end
