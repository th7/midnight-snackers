package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public interface MechanismValue {
    String asked();

    String label();

    String unit();

    String says();

    double byDefault();

    double least();

    double most();

    default Checked<Double> admits(double value) {
        if (!(value >= least() && value <= most())) {
            return Checked.rejected(
                    label() + " is from " + least() + " to " + most() + " " + unit() + ", not " + value);
        }
        return Checked.ok(value + 0.0);
    }

    static <V extends Enum<V> & MechanismValue> Checked<EnumMap<V, Double>> admitted(
            V[] all, Map<V, Double> given, EnumMap<V, Double> into) {
        for (V value : all) {
            Double asked = given.get(value);
            Checked<Double> admitted = value.admits(asked == null ? value.byDefault() : asked);
            if (admitted instanceof Checked.Rejected<Double> rejected) {
                return Checked.rejected(rejected.rule());
            }
            into.put(value, admitted.orElse(value.byDefault()));
        }
        return Checked.ok(into);
    }
}
