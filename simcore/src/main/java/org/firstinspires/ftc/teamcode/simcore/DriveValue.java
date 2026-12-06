package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum DriveValue implements MechanismValue {
    GEAR_RATIO("gear_ratio", "Gear ratio", ":1", "How many turns of a motor turn its wheel once.", 20, 1, 100),
    WHEEL_DIAMETER("wheel_diameter_m", "Wheel diameter", "m", "The diameter of each wheel.", 0.075, 0.02, 0.3),
    MASS("mass_kg", "Drivetrain mass", "kg", "The mass of the whole drivetrain and whatever it carries.", 15, 0.5, 60),
    TRACK_WIDTH(
            "track_width_m",
            "Track width",
            "m",
            "How far apart the left and right wheels are, center to center.",
            0.35,
            0.05,
            2),
    WHEELBASE(
            "wheelbase_m",
            "Wheelbase",
            "m",
            "How far apart the front and back wheels are, center to center.",
            0.3,
            0.05,
            2),
    TRACTION(
            "traction_m_s2",
            "Traction",
            "m/s^2",
            "The most a wheel's push can speed its share of the drivetrain up or slow it down: a wheel that asks for"
                    + " more slips.",
            8,
            0.1,
            50);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    DriveValue(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<DriveValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (DriveValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a drivetrain's value is " + String.join(", ", names) + ", not '" + asked + "'");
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
