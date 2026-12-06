package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum LiftValue implements MechanismValue {
    GEAR_RATIO("gear_ratio", "Gear ratio", ":1", "How many turns of the motor turn the spool once.", 20, 1, 1000),
    SPOOL_DIAMETER(
            "spool_diameter_m",
            "Spool diameter",
            "m",
            "The diameter the string winds onto, so one turn of the spool raises the carriage by pi times it.",
            0.04,
            0.005,
            0.5),
    MASS("mass_kg", "Carriage mass", "kg", "The mass of the carriage and whatever it carries.", 1, 0.01, 50),
    LOWER_STOP("lower_stop_m", "Lower stop", "m", "The height of the hard stop below.", 0, 0, 3),
    UPPER_STOP("upper_stop_m", "Upper stop", "m", "The height of the hard stop above.", 0.6, 0, 3),
    START("start_m", "Start height", "m", "Where the carriage is when the run starts.", 0, 0, 3);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    LiftValue(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<LiftValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (LiftValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a lift's value is " + String.join(", ", names) + ", not '" + asked + "'");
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
