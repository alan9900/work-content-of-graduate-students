function model = build_two_stage_traction_model()
%BUILD_TWO_STAGE_TRACTION_MODEL Rebuild the reference example with its historical gear data.
cfg = traction_parameters();
cfg.vehicle = rmfield(cfg.vehicle,'gearRatio');
cfg.vehicle.reducer.drivingTeeth = [22 27];
cfg.vehicle.reducer.drivenTeeth = [65 83];
cfg.vehicle.reducer.normalModule_mm = [1.63 1.80];
cfg.vehicle.reducer.normalPressureAngle_deg = [20 20];
cfg.vehicle.reducer.helixAngle_deg = [25 23];
model = build_traction_model(cfg);
end
