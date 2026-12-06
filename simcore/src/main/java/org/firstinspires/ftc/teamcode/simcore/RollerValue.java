package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum RollerValue implements MechanismValue {
    GEAR_RATIO("gear_ratio", "Gear ratio", ":1", "How many turns of the motor turn the roller once.", 5, 1, 1000),
    MASS(
            "mass_kg",
            "Mass",
            "kg",
            "The mass of the roller and whatever turns with it, taken as a solid disc.",
            0.5,
            0.01,
            20),
    RADIUS("radius_m", "Radius", "m", "The radius of the roller, taken as a solid disc.", 0.05, 0.005, 0.5);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    RollerValue(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<RollerValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (RollerValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a roller's value is " + String.join(", ", names) + ", not '" + asked + "'");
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
