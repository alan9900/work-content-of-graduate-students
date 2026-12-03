function driver = traction_driver_settings(brakeLimit_Nm)
%TRACTION_DRIVER_SETTINGS Driving-cycle controller and brake actuator scaling.
driver.accelPID = [100 1 0];
driver.brakePID = [10 0.1 0];
driver.accelGain_Nm = 8;
driver.brakeGain_Nm = 800;
driver.brakeLimit_Nm = brakeLimit_Nm;
driver.brakeTanhScale_ms = 0.8;
driver.brakeDeadband_ms = 0.020;
driver.accelIntegralLimit = 1.6;
driver.brakeIntegralLimit = 0.09;
end
