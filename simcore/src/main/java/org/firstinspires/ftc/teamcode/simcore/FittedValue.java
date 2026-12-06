package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;

public enum FittedValue implements MechanismValue {
    KS(
            "ks_volts",
            "kS",
            "V",
            "The voltage it takes to start the motor turning, as fitted at its encoder. Reginald's front flywheel's by"
                    + " default.",
            2.69,
            0,
            12),
    KV(
            "kv_volt_seconds_per_tick",
            "kV",
            "V s/tick",
            "The voltage that holds each tick a second of speed at the motor's encoder, as fitted: from ten times faster"
                    + " than a bare HD Hex turns free to ten times slower than a Core Hex. Reginald's front flywheel's by"
                    + " default.",
            0.004084,
            0.0004,
            0.2),
    KA(
            "ka_volt_seconds_squared_per_tick",
            "kA",
            "V s^2/tick",
            "The voltage that gains each tick a second of speed each second at the motor's encoder, as fitted, with"
                    + " whatever the motor turns. Reginald's front flywheel's by default.",
            0.00386,
            0.00001,
            1);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    FittedValue(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static Checked<FittedValue> named(String asked) {
        List<String> names = new ArrayList<>();
        for (FittedValue value : values()) {
            if (value.asked.equals(asked)) {
                return Checked.ok(value);
            }
            names.add(value.asked);
        }
        return Checked.rejected("a fitted value is " + String.join(", ", names) + ", not '" + asked + "'");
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
