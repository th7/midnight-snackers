package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

public final class RigConditions {
    private final EnumMap<RigCondition, Double> values;
    private final DeviceName voltageSensor;

    private RigConditions(EnumMap<RigCondition, Double> values, DeviceName voltageSensor) {
        this.values = values;
        this.voltageSensor = voltageSensor;
    }

    public static RigConditions defaults() {
        EnumMap<RigCondition, Double> values = new EnumMap<>(RigCondition.class);
        for (RigCondition condition : RigCondition.values()) {
            values.put(condition, condition.byDefault());
        }
        return new RigConditions(values, DeviceName.controlHub());
    }

    public static Checked<RigConditions> of(Map<RigCondition, Double> given, DeviceName voltageSensor) {
        return MechanismValue.admitted(RigCondition.values(), given, new EnumMap<>(RigCondition.class))
                .then(values -> ordered(new RigConditions(values, voltageSensor)));
    }

    private record Ordered(RigCondition lower, RigCondition upper) {}

    private static List<Ordered> pairs() {
        return List.of(
                new Ordered(RigCondition.FLATTEST_VOLTS, RigCondition.FRESHEST_VOLTS),
                new Ordered(RigCondition.SHORTEST_LOOP_SECONDS, RigCondition.LOOP_SECONDS),
                new Ordered(RigCondition.LOOP_SECONDS, RigCondition.SHORTEST_HICCUP_SECONDS),
                new Ordered(RigCondition.SHORTEST_HICCUP_SECONDS, RigCondition.LONGEST_HICCUP_SECONDS));
    }

    private static Checked<RigConditions> ordered(RigConditions conditions) {
        for (Ordered pair : pairs()) {
            double lower = conditions.value(pair.lower());
            double upper = conditions.value(pair.upper());
            if (lower > upper) {
                return Checked.rejected(pair.lower().label()
                        + " may not be more than " + pair.upper().label().toLowerCase(Locale.ROOT)
                        + ", not " + lower + " " + pair.lower().unit()
                        + " against " + upper + " " + pair.upper().unit());
            }
        }
        return Checked.ok(conditions);
    }

    public double value(RigCondition condition) {
        return values.getOrDefault(condition, condition.byDefault());
    }

    Noise.Loop steadyLoop() {
        return Noise.Loop.steady(
                period(),
                value(RigCondition.SHORTEST_LOOP_SECONDS),
                value(RigCondition.SHORTEST_HICCUP_SECONDS),
                value(RigCondition.LONGEST_HICCUP_SECONDS));
    }

    Noise.Loop variedLoop() {
        return Noise.Loop.varied(
                period(),
                value(RigCondition.LOOP_SPREAD),
                value(RigCondition.HICCUP_CHANCE),
                value(RigCondition.SHORTEST_LOOP_SECONDS),
                value(RigCondition.SHORTEST_HICCUP_SECONDS),
                value(RigCondition.LONGEST_HICCUP_SECONDS));
    }

    private Seconds period() {
        return Seconds.of(value(RigCondition.LOOP_SECONDS)).orElse(Seconds.zero());
    }

    public DeviceName voltageSensor() {
        return voltageSensor;
    }

    public boolean asBuilt() {
        return equals(defaults());
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof RigConditions that
                && values.equals(that.values)
                && voltageSensor.equals(that.voltageSensor);
    }

    @Override
    public int hashCode() {
        return values.hashCode() * 31 + voltageSensor.hashCode();
    }

    @Override
    public String toString() {
        return "conditions " + values + " read by " + voltageSensor;
    }
}
