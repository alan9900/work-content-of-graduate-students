function c = research_inputs()
% User-editable estimates. Geometry units are mm. Each DOE is centered on x0.
c.base = leaf2012_parameters();
c.x0 = [160 1 31 1];                  % stack, gap, stage-1 wheel teeth, gear size scale
c.gearScales = [1 1.35];              % nominal and enlarged module/face-width families
c.delta = [8 .08 1];
c.h = 1;                               % interval duration, s
c.initial_C = 25; c.boundary_C = 25;   % common ambient and inlet, degC
c.dynamicOil = true; c.referenceOil_C = 25;
c.motorActive_kg = 43; c.motorFixed_kg = 15; c.reducerCase_kg = 6.8;
c.gapSensitivity = .35;                % d ln(torque constant)/d ln(gap) = -0.35
c.rippleGapExponent = 1.1;             % estimated harmonic attenuation
c.endCopperFraction = .25;             % fixed end-turn resistance fraction
c.thermalAreaExponent = .65;           % effective conductance vs stack ratio
c.windingLimit_C = 150; c.magnetLimit_C = 100; c.oilLimit_C = 100;
c.bearingLimit_C = 110; c.caseLimit_C = 90;
c.currentLimit_Arms = 480/sqrt(2);
c.minimumSpeed_kph = 120; c.minimumGrade_pct = 20;
c.gradeSpeed_kph = 10; c.performanceEfficiency = .94;
c.bendingAllow_MPa = 450; c.contactAllow_MPa = 1550;
c.loadFactor = 1.25; c.lewisFactor = .32; c.contactFactor = 190;
c.rippleLimit_pct = 40;
c.scoreWeights = [.5 .5];             % inverse torque and relative ripple in the score denominator
end
