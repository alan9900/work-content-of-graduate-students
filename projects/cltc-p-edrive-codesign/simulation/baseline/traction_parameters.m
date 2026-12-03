function cfg = traction_parameters()
%TRACTION_PARAMETERS Published baseline and explicit reconstruction inputs.

% Table 5. Geometric dimensions are in SI units.
motor.polePairs = 4;
motor.slots = 48;
motor.statorRadius = 0.132;
motor.rotorRadius = 0.080;
motor.rotorBoreRadius = 0.055;
motor.airGap = 0.00075;
motor.stackLength = 0.084;
motor.laminationFactor = 0.95;
motor.magnetLength = 0.0179;
motor.magnetThickness = 0.0072;
motor.magnetAngle_deg = 150;
motor.Br25_T = 1.03;
motor.currentLimit_Arms = 216;
motor.voltageLimit_Vrms = 170;
motor.peakTorque25_Nm = 360;
motor.baseSpeed25_rpm = 1250;
motor.slotFill = 0.45;
motor.density_kgm3 = [7650 7500 8940]; % steel, magnet, copper
motor.specificHeat_JkgK = [460 502 385];
motor.conductivity_WmK = [51.9 47.3 400 0.26]; % plus insulation

% Engineering estimates for the default saturated dq surrogate.
motor.pmFlux25_Wb = 0.16085;
motor.pmFluxTempCoeff_K = 0.00105;
motor.Ld_H = 0.00119;
motor.Lq0_H = 0.002043;
motor.qSaturation_Apeak = 349;
motor.phaseResistance25_Ohm = 0.064;
motor.copperTempCoeff_K = 0.00393;
motor.mechanicalRef_W = 125;
motor.mechanicalRef_rpm = 5000;
motor.mechanicalExponent = 2;
% Hysteresis and eddy terms at 1300 rpm for the stator.
motor.statorHysteresis_W = 112.7;
motor.statorEddy_W = 0.91;
motor.rotorIronRef_W = 20;
motor.rotorShareOfCommonIron = 0.155;
cfg.motor = motor;

% Table 6, with assumed ambient air density and brake/accelerator scaling.
cfg.vehicle.mass_kg = 1375;
cfg.vehicle.wheelRadius_m = 16 * 0.0254;
cfg.vehicle.frontArea_m2 = 2.57;
cfg.vehicle.dragCoeff = 0.26;
cfg.vehicle.rollingCoeff = 0.01;
cfg.vehicle.gearRatio = 8;
cfg.vehicle.airDensity_kgm3 = 1.225;
cfg.vehicle.gravity_ms2 = 9.80665;
cfg.driver = traction_driver_settings(2200);

% Fig. 7 links. Nodes: yoke, slot, tooth, tip, air gap, rotor, PM.
% A zero destination means ambient air. Effective RC values are estimated
% from the transient cycle trends in Figs. 12 and 14.
cfg.thermal.edgeFrom = [1 1 2 2 3 4 5 6 1 2 4 5 6 7]';
cfg.thermal.edgeTo   = [2 3 3 4 4 5 6 7 0 0 0 0 0 0]';
cfg.thermal.R_KW = [0.060 0.019 0.056 0.240 0.024 0.870 0.720 ...
    0.072 0.061 0.216 0.38 5.40 1.26 7.0]';
cfg.thermal.speedSensitivity = [0 0 0 0 0 2.4 2.4 0 0 0 0.5 0.7 0 0.25]';
cfg.thermal.speedRef_rpm = 5000;
cfg.thermal.speedExponent = 0.8;
magnetVolume_m3 = 2 * (2*motor.polePairs) * motor.magnetLength * ...
    motor.magnetThickness * motor.stackLength;
pmCapacity_JK = magnetVolume_m3 * motor.density_kgm3(2) * motor.specificHeat_JkgK(2);
cfg.thermal.C_JK = [4800 735 2250 450 3 1660 pmCapacity_JK]';
cfg.thermal.statorIronShare = [0.44 0.46 0.10]'; % yoke, tooth, tip
cfg.thermal.ambient_degC = 20;
cfg.thermal.initial_degC = 20;
cfg.thermal.step_s = 1;
cfg.simulation.step_s = 0.02;
end
