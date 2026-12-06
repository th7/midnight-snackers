package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum PositionServoValue implements MechanismValue {
    SLEW(
            "slew_s_per_60deg",
            "Slew",
            "s per 60 deg",
            "How long the servo takes to turn its horn 60 degrees toward the angle its pulse asks for. REV's sheet gives"
                    + " 0.14 s at 6 V, which is 0.168 s at the hub's 5 V.",
            0.168,
            0.05,
            2),
    START("start_deg", "Start angle", "deg", "Where the horn is when the run starts, from level.", 0, -135, 135);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    PositionServoValue(
            String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<PositionServoValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (PositionServoValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a servo's value is " + String.join(", ", names) + ", not '" + asked + "'");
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
