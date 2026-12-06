package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public sealed interface RunsOn permits RunsOn.Physical, RunsOn.Fitted {
    String PHYSICAL = "physical";
    String FITTED = "fitted";

    static RunsOn physical() {
        return new Physical();
    }

    static Checked<RunsOn> fitted(Map<FittedValue, Double> given) {
        return MechanismValue.admitted(FittedValue.values(), given, new EnumMap<>(FittedValue.class))
                .then(values -> Feedforward.of(
                                values.getOrDefault(FittedValue.KS, FittedValue.KS.byDefault()),
                                values.getOrDefault(FittedValue.KV, FittedValue.KV.byDefault()),
                                values.getOrDefault(FittedValue.KA, FittedValue.KA.byDefault()))
                        .map(feedforward -> new Fitted(values, feedforward)));
    }

    static Checked<RunsOn> named(String asked, Map<FittedValue, Double> given) {
        if (asked.equals(PHYSICAL)) {
            return Checked.ok(physical());
        }
        if (asked.equals(FITTED)) {
            return fitted(given);
        }
        return Checked.rejected("a mechanism runs on " + PHYSICAL + " or " + FITTED + " values, not '" + asked + "'");
    }

    String asked();

    record Physical() implements RunsOn {
        @Override
        public String asked() {
            return PHYSICAL;
        }

        @Override
        public String toString() {
            return "physical values";
        }
    }

    final class Fitted implements RunsOn {
        private final EnumMap<FittedValue, Double> values;
        private final Feedforward feedforward;

        private Fitted(EnumMap<FittedValue, Double> values, Feedforward feedforward) {
            this.values = values;
            this.feedforward = feedforward;
        }

        @Override
        public String asked() {
            return FITTED;
        }

        public double value(FittedValue value) {
            return values.getOrDefault(value, value.byDefault());
        }

        public Feedforward feedforward() {
            return feedforward;
        }

        @Override
        public boolean equals(Object other) {
            return other instanceof Fitted that && values.equals(that.values);
        }

        @Override
        public int hashCode() {
            return values.hashCode();
        }

        @Override
        public String toString() {
            return "fitted values " + feedforward;
        }
    }
}
