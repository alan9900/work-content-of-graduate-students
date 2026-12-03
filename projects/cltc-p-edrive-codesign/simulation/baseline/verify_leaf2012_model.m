function summary = verify_leaf2012_model()
%VERIFY_LEAF2012_MODEL Check the default LEAF mechanical cycle and export it.
root = traction_runtime();
[trace,summary] = run_traction_cycle();
ws = get_param('traction_leaf2012','ModelWorkspace');
cfg = getVariable(ws,'cfg');
source = leaf2012_parameters();
assert(isequaln(cfg.motor,source.motor) && isequaln(cfg.vehicle,source.vehicle) ...
    && isequaln(cfg.cooling,source.cooling) && isequaln(cfg.teardown,source.teardown) ...
    && isequaln(cfg.driver,source.driver), ...
    'The saved LEAF configuration differs from the parameter file; rebuild first.');
assert(cfg.simulation.mechanicalOnly && isempty(getVariable(ws,'lut')));
assert(summary.cycle == "CLTC-P" && summary.duration_s == 1800);
assert(abs(summary.ref_distance_km-14.47975) < 1e-6);
assert(all(isfinite(trace{:,:}),'all') && all(diff(trace.time_s)>0));

v = trace.speed_kph/3.6;
wheelRPM = v*60/(2*pi*cfg.vehicle.wheelRadius_m);
assert(max(abs(trace.wheel_rpm-wheelRPM)) < 1e-8);
assert(max(abs(trace.gear_mid_rpm-wheelRPM*74/17)) < 1e-8);
assert(max(abs(trace.motor_rpm-trace.gear_mid_rpm*31/17)) < 1e-8);
assert(max(abs(trace.gear_mid_torque_Nm-trace.motor_torque_Nm*31/17)) < 1e-8);
assert(max(abs(trace.wheel_drive_torque_Nm-trace.gear_mid_torque_Nm*74/17)) < 1e-8);
omega = trace.motor_rpm*(2*pi/60);
limit = cfg.motor.peakPower_W./max(omega,cfg.motor.peakPower_W/cfg.motor.peakTorque_Nm);
limit(trace.motor_rpm >= cfg.vehicle.reducer.inputSpeedMax_rpm) = 0;
assert(max(abs(trace.torque_limit_Nm-limit)) < 1e-8);
assert(all(trace.motor_torque_Nm >= 0 & trace.motor_torque_Nm <= limit+1e-8));
assert(max(abs(trace.shaft_power_W-trace.motor_torque_Nm.*omega)) < 1e-7);
assert(max(trace.shaft_power_W) <= cfg.motor.peakPower_W+1e-7);
wheelPower = trace.wheel_drive_torque_Nm.*trace.wheel_rpm*(2*pi/60);
assert(max(abs(wheelPower-trace.shaft_power_W)) < 1e-7);

% Independent vehicle energy balance, including the implemented friction brake.
roadForce = cfg.vehicle.mass_kg*cfg.vehicle.gravity_ms2*cfg.vehicle.rollingCoeff ...
    + 0.5*cfg.vehicle.airDensity_kgm3*cfg.vehicle.dragCoeff*cfg.vehicle.frontArea_m2.*v.^2;
brakeForce = trace.brake_command_Nm.*tanh(v/cfg.driver.brakeTanhScale_ms)/cfg.vehicle.wheelRadius_m;
work_J = trapz(trace.time_s,(roadForce+brakeForce).*v);
kineticChange_J = cfg.vehicle.mass_kg*(v(end)^2-v(1)^2)/2;
shaftWork_J = trapz(trace.time_s,trace.shaft_power_W);
balance = abs(shaftWork_J-work_J-kineticChange_J)/shaftWork_J;
assert(shaftWork_J > 0 && balance < 5e-4,'Unexpected mechanical energy imbalance.');

outDir = fullfile(root,'results','LEAF2012');
if ~isfolder(outDir)
    mkdir(outDir);
end
seconds = abs(trace.time_s-round(trace.time_s)) < 1e-8;
sampled = trace(seconds,:);
sampled.time_s = round(sampled.time_s);
writetable(sampled,fullfile(outDir,'CLTC-P_mechanical_1s.csv'));
writetable(summary,fullfile(outDir,'CLTC-P_mechanical_summary.csv'));
fprintf('Two-stage speed, torque, power and vehicle energy checks passed. Relative energy residual %.3g.\n',balance);
disp(summary);
end
