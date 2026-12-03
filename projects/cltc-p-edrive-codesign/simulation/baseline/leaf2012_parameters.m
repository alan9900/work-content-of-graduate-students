function cfg = leaf2012_parameters()
%LEAF2012_PARAMETERS 2012 US LEAF SV, EM61 motor and RE1F61A reduction gear.
% Geometry is the reconstruction selected in the shared design description.
% Teardown data and single-point excitation are kept separate from model limits.
cfg.modelName = 'traction_leaf2012';
cfg.sourceURL = '';

motor.name = 'EM61';
motor.type = 'IPMSM';
motor.peakPower_W = 80000;
motor.peakTorque_Nm = 280;
motor.polePairs = 4;
motor.slots = 48;
motor.phases = 3;

% Motor Design tutorial geometry. Layers are ordered as flat magnet, V magnet.
g.statorOD_mm = 198;
g.statorID_mm = 132;
g.statorStack_mm = 160;
g.toothWidth_mm = 4.15;
g.slotDepth_mm = 21.1;
g.slotOpening_mm = 2.814;
g.toothTipDepth_mm = 1.2;
g.slotBottomRadius_mm = 2;
g.toothTipAngle_deg = 27;
g.airGap_mm = 1;
g.sleeveThickness_mm = 0;
g.rotorOD_mm = g.statorID_mm - 2*g.airGap_mm;
g.shaftDiameter_mm = 44.45;
g.shaftType = 'solid';
g.rotorStack_mm = 150;
g.activeOverlap_mm = min(g.statorStack_mm,g.rotorStack_mm);
g.magnetAxialLength_mm = 150;
g.magnetAxialSegments = 18;
g.magnetThickness_mm = [3.862 2.6];
g.magnetLongSide_mm = [13.9 21.33];
g.bridgeThickness_mm = [0.6 7.65];
g.webThickness_mm = [21 2.5];
g.webLength_mm = [0 0];
g.magnetIncludedAngle_deg = [180 124];
g.poleArcElectrical_deg = [150 159];
g.rotorHolePitchDiameter_mm = [63.94 124];
g.rotorHoleCount = [8 8];
g.rotorHoleDiameter_mm = [9.88 5.1];
g.rotorHolePosition_deg = [0 22.5];
g.overallLength_mm = 260;
g.endWindingOverhang_mm = [30 30];
g.endWindingExtension_mm = [5 5];
motor.geometry = g;

w.connection = 'star';
w.layout = 'distributed lap';
w.layers = 1;
w.turnsPerCoil = 6;
w.coilPitch_slots = 5;
w.parallelPaths = 2;
w.slotsPerPolePerPhase = motor.slots/(2*motor.polePairs*motor.phases);
w.fundamentalWindingFactor = 0.9659;
w.bareWireDiameter_mm = 0.800;
w.insulatedWireDiameter_mm = 0.885;
w.strandsPerTurn = 20;
w.conductorsPerSlot = 120;
w.slotLinerThickness_mm = 0.25;
w.wireSpacing_mm = 0.02;
w.copperSlotFill = 0.5197;
w.slotArea_mm2 = 116.1;
w.slotCopperArea_mm2 = 60.32;
w.calculatedWedgeDepth_mm = 0.4834;
motor.winding = w;
motor.materials = struct('stator','30DH','rotor','30DH','magnet','N30UH','winding','Copper');

% Tutorial electromagnetic operating point, not a certified inverter rating.
op.dcLink_V = 375;
op.lineCurrentPeak_A = 480;
op.phaseCurrentRms_A = op.lineCurrentPeak_A/sqrt(2); % star, sinusoidal
op.speed_rpm = 3000;
op.advanceElectrical_deg = 45;
op.winding_degC = 65;
op.magnet_degC = 65;
op.waveform = 'sinusoidal';
op.magnetization = 'parallel';
motor.referencePoint = op;
cfg.motor = motor;

% Housing water jacket and the reference coolant condition.
c.housingOD_mm = 252;
c.channelToLamination_mm = 10;
c.channelHeight_mm = 5;
c.channelWidth_mm = 30;
c.channelSpacing_mm = 35;
c.endCapLength_mm = [30 30];
c.endCapThickness_mm = [10 10];
c.endShaftDiameter_mm = [20 20];
c.bearingOD_mm = [45 45];
c.bearingWidth_mm = [12 12];
c.fluid = 'EGW 50/50';
c.flow_Lmin = 6.5;
c.inlet_degC = 65;
c.channelCount = 3;
c.parallelPaths = 1;
c.channelArea_mm2 = 150;
c.flowPathLength_mm = 2110.75;
c.density_kgm3 = 1051;
c.specificHeat_JkgK = 3504;
c.conductivity_WmK = 0.411;
c.dynamicViscosity_Pas = 0.001372;
c.kinematicViscosity_m2s = 1.305e-6;
c.calculatedVelocity_ms = 0.7237;
c.calculatedPressureDrop_Pa = 2630;
cfg.cooling = c;

% ORNL teardown comparison; these measurements do not replace tutorial geometry.
bench.statorOD_mm = 198.12;
bench.statorID_mm = 130.96;
bench.statorStack_mm = 151.38;
bench.rotorOD_mm = 129.97;
bench.rotorStack_mm = 151.16;
bench.airGap_mm = (bench.statorID_mm-bench.rotorOD_mm)/2;
bench.shaftDiameter_mm = 44.45;
bench.rotorWithMagnets_kg = 16.45;
bench.magnetMass_kg = 1.895;
bench.rotorInertia_kgm2 = 0.0347;
cfg.teardown = bench;

% Service-manual teeth; normal geometry and shaft layout from the reference design.
r.name = 'RE1F61A';
r.drivingTeeth = [17 17];
r.drivenTeeth = [31 74];
r.stageRatio = r.drivenTeeth./r.drivingTeeth;
r.totalRatio = prod(r.stageRatio);
r.manualRatio = 7.937;
r.normalModule_mm = [1.75 2.03];
r.normalPressureAngle_deg = [20 20];
r.helixAngle_deg = [28 20]; % absolute values for the two meshes
r.faceWidth_mm = [25 25 25 25];
r.transverseModule_mm = r.normalModule_mm./cosd(r.helixAngle_deg);
r.drivingPitchDiameter_mm = r.transverseModule_mm.*r.drivingTeeth;
r.drivenPitchDiameter_mm = r.transverseModule_mm.*r.drivenTeeth;
r.referenceCenterDistance_mm = (r.drivingPitchDiameter_mm+r.drivenPitchDiameter_mm)/2;
r.intermediateShaftSpans_mm = [22.5 26.5 22.5];
r.supportSpacing_mm = sum(r.intermediateShaftSpans_mm);
r.referenceShaftLayout_deg = 30;
r.oilFill_L = 1.1;
r.inputSpeedMax_rpm = 10400;
r.inputBearingDescription = 'similar to 6207 ball bearing';

v.trim = '2012 Nissan LEAF ZE0, US SV';
v.driveLayout = 'FWD';
v.seats = 5;
v.curbMass_kg = 1535.4;
v.payload_kg = 75;
v.mass_kg = v.curbMass_kg+v.payload_kg;
v.grossMassMax_kg = 1960.4;
v.lengthWidthHeight_mm = [4445 1770.4 1549.4];
v.wheelbase_mm = 2700;
v.trackFrontRear_mm = [1539.2 1534.2];
v.groundClearance_mm = 160;
v.tire = 'P205/55R16';
v.wheelRadius_m = 0.315;
v.frontArea_m2 = 2.27;
v.dragCoeff = 0.29;
v.rollingCoeff = 0.00915;
v.airDensity_kgm3 = 1.225;
v.gravity_ms2 = 9.81;
v.grade_deg = 0;
v.batteryNominal_kWh = 24;
v.batteryCells = 192;
v.batteryModules = 48;
v.reducer = r;
cfg.vehicle = v;

% The simulated driver uses friction braking. No SV service-brake torque
% rating is given, so its wheel-torque request has no hardware upper bound.
cfg.driver = traction_driver_settings(Inf);
cfg.simulation.step_s = 0.02;
end
