package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum RevMotor {
    HD_HEX("REV HD Hex (bare)", 6000, 0.105, 8.5, 28, MotorType.ULTRAPLANETARY_HD_HEX),
    CORE_HEX("REV Core Hex", 125, 3.2, 4.4, 288, MotorType.CORE_HEX);

    public static final double SHEET_VOLTS = 12;
    private static final double RADIANS_PER_SECOND_PER_RPM = 2 * StrictMath.PI / 60;

    private final String label;
    private final double freeRpm;
    private final double stallNewtonMetres;
    private final double stallAmps;
    private final double countsPerTurn;
    private final MotorType configuredAs;

    RevMotor(
            String label,
            double freeRpm,
            double stallNewtonMetres,
            double stallAmps,
            double countsPerTurn,
            MotorType configuredAs) {
        this.label = label;
        this.freeRpm = freeRpm;
        this.stallNewtonMetres = stallNewtonMetres;
        this.stallAmps = stallAmps;
        this.countsPerTurn = countsPerTurn;
        this.configuredAs = configuredAs;
    }

    public static Checked<RevMotor> named(String asked) {
        List<String> labels = new ArrayList<>();
        for (RevMotor motor : values()) {
            if (motor.label.equals(asked)) {
                return Checked.ok(motor);
            }
            labels.add(motor.label);
        }
        return Checked.rejected("a motor is " + String.join(" or ", labels) + ", not '" + asked + "'");
    }

    public String label() {
        return label;
    }

    public double freeRadiansPerSecond() {
        return freeRpm * RADIANS_PER_SECOND_PER_RPM;
    }

    public double stallNewtonMetres() {
        return stallNewtonMetres;
    }

    public double stallAmps() {
        return stallAmps;
    }

    public double countsPerTurn() {
        return countsPerTurn;
    }

    public MotorType configuredAs() {
        return configuredAs;
    }

    public double torque(double volts, double radiansPerSecond) {
        return stallNewtonMetres * driven(volts, radiansPerSecond);
    }

    public double amps(double volts, double radiansPerSecond) {
        return stallAmps * driven(volts, radiansPerSecond);
    }

    private double driven(double volts, double radiansPerSecond) {
        return volts / SHEET_VOLTS - radiansPerSecond / freeRadiansPerSecond();
    }
}
