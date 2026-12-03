function s = research_summary(a,t)
c = a.c; p = a.g.p; v = a.v;
s = table(a.x(1),a.x(2),a.x(3),'VariableNames',{'stack_mm','gap_mm','stage1WheelTeeth'});
s.ratio = a.ratio; s.distance_km = sum(t.speed_kph)*c.h/3600;
s.gearScale = a.x(4);
s.systemMass_kg = a.motorMass+a.gearMass;
s.terminal_kWh = sum(t.terminal_W)*c.h/3.6e6;
s.kWh_per_100km = 100*s.terminal_kWh/s.distance_km;
s.gearLoss_Wh = sum(t.mesh1_W+t.mesh2_W+t.bearing_W+t.churning_W)*c.h/3600;
s.motorLoss_Wh = sum(t.terminal_W-t.shaftPower_W)*c.h/3600;
s.meanTorque_Nm = a.meanTorque; s.ripple_pct = a.ripple; s.emScore = a.score;
s.hotspot_C = max(t.windingHot_C); s.magnet_C = max(t.magnet_C);
s.oil_C = max(t.oil_C); s.bearing_C = max(t.bearingHot_C); s.gearCase_C = max(t.gearCase_C);
s.thermalOK = all([s.hotspot_C,s.magnet_C,s.oil_C,s.bearing_C,s.gearCase_C] <= ...
    [c.windingLimit_C,c.magnetLimit_C,c.oilLimit_C,c.bearingLimit_C,c.caseLimit_C]);
s.invalidSamples = nnz(~t.mapValid);
s.minTorqueMargin_Nm = min(t.torqueMargin_Nm);
s.maxCurrent_Arms = max(t.current_Arms); s.maxLineVoltage_Vpk = max(t.lineVoltage_Vpk);
s.electricalOK = s.invalidSamples==0 && s.minTorqueMargin_Nm>=-1e-7 && ...
    s.maxCurrent_Arms<=c.currentLimit_Arms && s.maxLineVoltage_Vpk<=c.base.motor.referencePoint.dcLink_V && ...
    s.ripple_pct<=c.rippleLimit_pct;
% Short-duration speed and grade screens using the peak envelope.
s.kinematicSpeed_kph = v.reducer.inputSpeedMax_rpm*pi/30*v.wheelRadius_m/a.ratio*3.6;
speed = c.minimumSpeed_kph/3.6;
s.speedPowerMargin_kW = (c.base.motor.peakPower_W*c.performanceEfficiency - ...
    (v.mass_kg*v.gravity_ms2*v.rollingCoeff+.5*v.airDensity_kgm3*v.dragCoeff*v.frontArea_m2*speed^2)*speed)/1000;
grade = atan(c.minimumGrade_pct/100); speed = c.gradeSpeed_kph/3.6;
F = v.mass_kg*v.gravity_ms2*(sin(grade)+v.rollingCoeff*cos(grade))+ ...
    .5*v.airDensity_kgm3*v.dragCoeff*v.frontArea_m2*speed^2;
rpm = speed/v.wheelRadius_m*a.ratio*30/pi;
peak = min(c.base.motor.peakTorque_Nm*a.torqueScale,c.base.motor.peakPower_W/(rpm*pi/30));
s.gradeForceMargin_N = peak*a.ratio*c.performanceEfficiency/v.wheelRadius_m-F;
s.vehicleOK = s.kinematicSpeed_kph>=c.minimumSpeed_kph && s.speedPowerMargin_kW>=0 && s.gradeForceMargin_N>=0;
% Cycle maximum pinion load; no life/durability rating.
force = max(t.motorTorque_Nm)*[1;p.ratio(1)]./p.radius(:,1);
stressF = c.loadFactor*force./(1000*p.face.*(1000*p.module)*c.lewisFactor);
stressH = c.contactFactor*sqrt(c.loadFactor*force./(1000*p.face.*(2000*p.radius(:,1))).*(1+1./p.ratio));
s.bending_MPa = max(stressF); s.contact_MPa = max(stressH);
s.strengthOK = s.bending_MPa<=c.bendingAllow_MPa && s.contact_MPa<=c.contactAllow_MPa;
s.feasible = s.vehicleOK && s.electricalOK && s.strengthOK && s.thermalOK;
s.maxHeatResidual_W = max(abs(t.heatResidual_W));
s.maxDriveResidual_W = max(abs(t.driveResidual_W));
assert(all(isfinite(t{:,:}),'all') && s.maxHeatResidual_W<1e-4 && s.maxDriveResidual_W<1e-5);
end
