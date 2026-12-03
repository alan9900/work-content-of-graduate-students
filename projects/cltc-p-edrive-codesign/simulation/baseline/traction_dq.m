function [psiD,psiQ,torque,Pcu,Pst,Prt,Pmech,Vpeak] = traction_dq(id,iq,rpm,Tpm,motor)
%TRACTION_DQ Saturated phase-peak dq flux and power model used for the LUTs.
pmScale = 1 - motor.pmFluxTempCoeff_K .* (Tpm - 25);
psiD = motor.pmFlux25_Wb .* pmScale + motor.Ld_H .* id;
psiQ = motor.Lq0_H .* iq ./ sqrt(1 + (iq./motor.qSaturation_Apeak).^2);
torque = 1.5 * motor.polePairs .* (psiD.*iq - psiQ.*id);
phaseResistance = motor.phaseResistance25_Ohm .* ...
    (1 + motor.copperTempCoeff_K .* (Tpm - 25));
Pcu = 1.5 .* phaseResistance .* (id.^2 + iq.^2);

% Resultant flux with a residual leakage/local tooth-flux contribution.
% The rotor channel represents space harmonics, not synchronous excitation.
f = abs(rpm) ./ 1300;
flux = hypot(psiD,psiQ) ./ 0.23;
leakage = hypot(id,iq) ./ 216;
Bst = sqrt(0.22 .* pmScale.^2 + 0.75 .* flux.^2 + 0.16 .* leakage.^2);
commonIron = motor.statorHysteresis_W .* f .* Bst.^1.65 + ...
    motor.statorEddy_W .* (f .* Bst).^2;
Pst = (1-motor.rotorShareOfCommonIron) .* commonIron;
Prt = motor.rotorShareOfCommonIron .* commonIron + motor.rotorIronRef_W .* f.^1.55 .* ...
    (0.50 .* pmScale.^2 + 0.85 .* leakage.^1.6);
Pmech = motor.mechanicalRef_W .* (abs(rpm)./motor.mechanicalRef_rpm).^motor.mechanicalExponent;
Vpeak = motor.polePairs .* abs(rpm) .* (2*pi/60) .* hypot(psiD,psiQ);
end
