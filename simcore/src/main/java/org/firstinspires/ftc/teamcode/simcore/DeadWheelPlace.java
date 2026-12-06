package org.firstinspires.ftc.teamcode.simcore;

import java.util.Locale;

public enum DeadWheelPlace {
    PARALLEL(
            "Parallel dead wheel",
            "Its count rises as the drivetrain goes forward, with its port's motor direction left forward.",
            "Its count falls as the drivetrain goes forward, with its port's motor direction left forward."),
    PERPENDICULAR(
            "Perpendicular dead wheel",
            "Its count rises as the drivetrain goes left, with its port's motor direction left forward.",
            "Its count falls as the drivetrain goes left, with its port's motor direction left forward.");

    public static final String PORT = "port";
    public static final String DIRECTION = "direction";

    private final String label;
    private final String countsUpSays;
    private final String countsDownSays;

    DeadWheelPlace(String label, String countsUpSays, String countsDownSays) {
        this.label = label;
        this.countsUpSays = countsUpSays;
        this.countsDownSays = countsDownSays;
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String key(String part) {
        return asked() + "_" + part;
    }

    public String label() {
        return label;
    }

    public DriveSlot portByDefault(DriveLayout layout) {
        return switch (layout) {
            case MECANUM -> this == PARALLEL ? DriveSlot.RIGHT_BACK : DriveSlot.LEFT_FRONT;
            case TANK -> this == PARALLEL ? DriveSlot.RIGHT : DriveSlot.LEFT;
        };
    }

    public String says(DeadWheelCount counts) {
        return counts == DeadWheelCount.COUNTS_UP ? countsUpSays : countsDownSays;
    }
}
