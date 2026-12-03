function p = leaf_gearbox_parameters(cfg)
% Quantities are SI unless the name specifies otherwise. See 减速器损耗与热网络.md.
if nargin == 0, cfg = leaf2012_parameters(); end
r = cfg.vehicle.reducer;
p.ratio = r.drivenTeeth(:)./r.drivingTeeth(:);
p.radius = [r.drivingPitchDiameter_mm(:),r.drivenPitchDiameter_mm(:)]*0.0005;
p.module = r.normalModule_mm(:)*1e-3;
p.tipRadius = p.radius + p.module;  % standard addendum; no known profile shifts
p.face = min(reshape(r.faceWidth_mm,2,2),[],1)'*1e-3;
p.beta = deg2rad(r.helixAngle_deg(:));
p.alphaN = deg2rad(r.normalPressureAngle_deg(:));
p.alphaT = atan(tan(p.alphaN)./cos(p.beta));
p.g = cfg.vehicle.gravity_ms2;
% Axis x along the shafts, z upwards. The included projection angle is from
% the existing design; the absolute mounting angle and hand are assumptions.
inclination = [-35;-35+r.referenceShaftLayout_deg];
p.line = [cosd(inclination),sind(inclination)];
dz = sum(p.radius,2).*p.line(:,2);
p.height = [-sum(dz);-dz(2);0];
p.hand = [1;-1];
p.span = [0.064;r.supportSpacing_mm/1000;0.090];
p.position = [0.032;r.intermediateShaftSpans_mm(1)/1000; ...
    sum(r.intermediateShaftSpans_mm(1:2))/1000;0.045];
p.shaftGear = [1;2;2;3];

% Shore & Kadiric Table 4 reference fluid; rheology below needs bench data.
p.nu40 = 27.3; p.nu100 = 5.9; % mm^2/s
points = log10(log10([p.nu40 p.nu100]+0.7));
p.waltherB = (points(1)-points(2))/log10(373.15/313.15);
p.waltherA = points(1)+p.waltherB*log10(313.15);
p.rho20 = 839; p.expansion = 0.0007; p.oilK = 0.16; p.oilCp = 2000;
p.muBoundary = 0.13; p.roelandsZ = 0.62; p.eyringPa = 5e6;
p.shearLimitSlope = 0.075; p.roughness = hypot(0.23e-6,0.23e-6);
p.steelE = 210e9; p.poisson = 0.30; p.steelK = 46;
p.steelDensity = 7850; p.steelCp = 470;
p.oilLitres = r.oilFill_L;
p.oilLevel = -0.033; % surface z relative to output shaft, m; independent of unknown casing volume curve
p.fillFraction = 0.25; p.radialClearance = [8;8;10;12]*1e-3;
p.axialClearance = [6;6;6;8]*1e-3;
% Equivalent open 62-series bearings. Dimensions and C0 refer to assumed sizes.
p.bore_mm = [35;35;40;40;45;45]; p.od_mm = [72;72;80;80;85;85];
p.C0_N = [15.3;15.3;19;19;21.6;21.6]*1e3;
p.bearingShaft = [1;1;2;2;3;3]; p.locating = [1;3;5];
p.axialPreload = [0;0;0;0;0;0];
p.sealTorque = zeros(6,1); % unsealed bearing contacts; shaft lip seals outside scope
p.bearingBoundaryMu = 0.15; p.bearingFilmMu = 0.10; % SKF transmission-fluid values
p.runInRPM = 1; % continuous kinetic-friction transition at standstill

% Thermal nodes: three shaft/gear assemblies, six bearings, sump, casing.
blankBore = [0.018;0.030;0.018;0.060];  % effective inner diameters
tip = reshape(p.tipRadius.',[],1);
blankMass = p.steelDensity*pi*(tip.^2-(blankBore/2).^2).*repelem(p.face,2);
p.shaftMass = [0.9;1.2;2.8] + [blankMass(1);sum(blankMass(2:3));blankMass(4)];
bearingMass = [0.29;0.29;0.37;0.37;0.42;0.42];
p.capacity = [p.shaftMass*p.steelCp;bearingMass*p.steelCp; ...
    p.oilLitres*1e-3*p.rho20*p.oilCp;6.8*900]; % J/K
% Heat conductance G = 1/R in W/K, provisional until identified on the EDU.
p.GshaftBearing = [9;9;11;11;13;13];
p.GbearingCase = [8;8;10;10;12;12];
p.GbearingOil = [0.7;0.7;1;1;1.5;1.5];
p.GgearOilStill = [0.6;0.9;1.5]; p.GgearOilSplash = [2.0;3.5;6.0];
p.GoilCase = [3.0;9.0]; % static plus speed-dependent term at 1000 output rpm
p.GcaseAir = [2.5;7.5]; % static plus speed-dependent term at 20 m/s
p.GcaseMotor = 3.0; % connection to prescribed motor casing temperature
p.wheelRadius = cfg.vehicle.wheelRadius_m;
p.ambient_C = 65; p.initial_C = 65*ones(11,1);
p.lossScale = 1;
% Temperature/speed/load grid for both pinions; four logarithm-like low-load points.
p.torqueAxis = [0 0.5 2 5 10 20 35 55 85 125 180 240 300 400 525 600];
p.rpmAxis = [0 8 30 100 300 700 1300 2200 3400 5000 7200 8800 10400 11000];
p.tempAxis = [0 15 25 40 55 65 75 90 105 125];
end
