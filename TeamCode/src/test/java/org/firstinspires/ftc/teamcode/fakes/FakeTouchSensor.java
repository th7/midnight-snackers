package org.firstinspires.ftc.teamcode.fakes;

import com.qualcomm.robotcore.hardware.TouchSensor;

public class FakeTouchSensor implements TouchSensor {
    public boolean pressed;

    @Override
    public double getValue() {
        return pressed ? 1 : 0;
    }

    @Override
    public boolean isPressed() {
        return pressed;
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Unknown;
    }

    @Override
    public String getDeviceName() {
        return "fake touch sensor";
    }

    @Override
    public String getConnectionInfo() {
        return "fake";
    }

    @Override
    public int getVersion() {
        return 0;
    }

    @Override
    public void resetDeviceConfigurationForOpMode() {}

    @Override
    public void close() {}
}
