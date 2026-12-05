package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum ArmValue {
    GEAR_RATIO("gear_ratio", "Gear ratio", ":1", "How many turns of the motor turn the arm once.", 60, 1, 1000),
    MASS("mass_kg", "Arm mass", "kg", "The mass of the arm and whatever it carries.", 0.5, 0.01, 20),
    PIVOT_TO_MASS(
            "pivot_to_mass_m",
            "Pivot to center of mass",
            "m",
            "How far the arm's center of mass is from its pivot.",
            0.2,
            0.01,
            2),
    LOWER_STOP(
            "lower_stop_deg",
            "Lower stop",
            "deg",
            "The angle of the hard stop below, up from horizontal.",
            -30,
            -180,
            180),
    UPPER_STOP(
            "upper_stop_deg",
            "Upper stop",
            "deg",
            "The angle of the hard stop above, up from horizontal.",
            90,
            -180,
            180),
    START(
            "start_deg",
            "Start angle",
            "deg",
            "Where the arm is when the run starts, up from horizontal.",
            -30,
            -180,
            180);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    ArmValue(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<ArmValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (ArmValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("an arm's value is " + String.join(", ", names) + ", not '" + asked + "'");
    }

    public Checked<Double> admits(double value) {
        if (!(value >= least && value <= most)) {
            return Checked.rejected(label + " is from " + least + " to " + most + " " + unit + ", not " + value);
        }
        return Checked.ok(value + 0.0);
    }

    public String asked() {
        return asked;
    }

    public String label() {
        return label;
    }

    public String unit() {
        return unit;
    }

    public String says() {
        return says;
    }

    public double byDefault() {
        return byDefault;
    }

    public double least() {
        return least;
    }

    public double most() {
        return most;
    }
}
