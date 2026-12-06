package org.firstinspires.ftc.teamcode.simcore;

import java.util.Locale;

public enum DeadWheelPlace {
    PARALLEL(
            "Parallel dead wheel",
            "rightBack",
            "Its count rises as the drivetrain goes forward, with its port's motor direction left forward.",
            "Its count falls as the drivetrain goes forward, with its port's motor direction left forward."),
    PERPENDICULAR(
            "Perpendicular dead wheel",
            "leftFront",
            "Its count rises as the drivetrain goes left, with its port's motor direction left forward.",
            "Its count falls as the drivetrain goes left, with its port's motor direction left forward.");

    public static final String PORT = "port";
    public static final String DIRECTION = "direction";

    private final String label;
    private final String portByDefault;
    private final String countsUpSays;
    private final String countsDownSays;

    DeadWheelPlace(String label, String portByDefault, String countsUpSays, String countsDownSays) {
        this.label = label;
        this.portByDefault = portByDefault;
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

    public String portByDefault() {
        return portByDefault;
    }

    public String says(DeadWheelCount counts) {
        return counts == DeadWheelCount.COUNTS_UP ? countsUpSays : countsDownSays;
    }
}
