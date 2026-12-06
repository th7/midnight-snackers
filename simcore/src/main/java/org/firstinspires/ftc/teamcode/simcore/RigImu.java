package org.firstinspires.ftc.teamcode.simcore;

public record RigImu(DeviceName name, HubMounting mounting) {
    public static final String NAME = "imu";
    public static final String LOGO = "imu_logo";
    public static final String USB = "imu_usb";
}
