package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum ContinuousServoValue implements MechanismValue {
    FULL_SPEED(
            "full_speed_rpm",
            "Full speed",
            "rpm",
            "How fast the servo turns at a 2500 microsecond pulse, the fastest REV's continuous mode turns it.",
            60,
            1,
            300);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    ContinuousServoValue(
            String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<ContinuousServoValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (ContinuousServoValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a continuous servo's value is " + String.join(", ", names) + ", not '" + asked + "'");
    }

    @Override
    public String asked() {
        return asked;
    }

    @Override
    public String label() {
        return label;
    }

    @Override
    public String unit() {
        return unit;
    }

    @Override
    public String says() {
        return says;
    }

    @Override
    public double byDefault() {
        return byDefault;
    }

    @Override
    public double least() {
        return least;
    }

    @Override
    public double most() {
        return most;
    }
}
