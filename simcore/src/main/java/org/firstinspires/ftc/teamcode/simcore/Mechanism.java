package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum Mechanism {
    LEFT_FRONT(
            "Left front",
            "the left front motor",
            Mechanism.ON_POSITIVE_POWER,
            "drives_backward",
            "drives_forward",
            "Positive power drives its wheel backward.",
            "Positive power drives its wheel forward."),
    RIGHT_FRONT(
            "Right front",
            "the right front motor",
            Mechanism.ON_POSITIVE_POWER,
            "drives_backward",
            "drives_forward",
            "Positive power drives its wheel backward.",
            "Positive power drives its wheel forward."),
    LEFT_BACK(
            "Left back",
            "the left back motor",
            Mechanism.ON_POSITIVE_POWER,
            "drives_forward",
            "drives_backward",
            "Positive power drives its wheel forward.",
            "Positive power drives its wheel backward."),
    RIGHT_BACK(
            "Right back",
            "the right back motor",
            Mechanism.ON_POSITIVE_POWER,
            "drives_forward",
            "drives_backward",
            "Positive power drives its wheel forward.",
            "Positive power drives its wheel backward."),
    INTAKE(
            "Intake",
            "the intake",
            Mechanism.ON_POSITIVE_POWER,
            "takes_in",
            "pushes_out",
            "Positive power takes pollen in.",
            "Positive power pushes pollen out."),
    SPINNER(
            "Spinner",
            "the spinner",
            Mechanism.ON_POSITIVE_POWER,
            "turns_clockwise",
            "turns_counterclockwise",
            "Positive power turns it clockwise from above.",
            "Positive power turns it counterclockwise from above."),
    FLYWHEEL_FRONT(
            "Front flywheel",
            "the front flywheel",
            Mechanism.ON_POSITIVE_POWER,
            "turns_counterclockwise",
            "turns_clockwise",
            "Positive power turns its motor counterclockwise, seen from its shaft.",
            "Positive power turns its motor clockwise, seen from its shaft."),
    FLYWHEEL_BACK(
            "Back flywheel",
            "the back flywheel",
            Mechanism.ON_POSITIVE_POWER,
            "turns_counterclockwise",
            "turns_clockwise",
            "Positive power turns its motor counterclockwise, seen from its shaft.",
            "Positive power turns its motor clockwise, seen from its shaft."),
    PARALLEL_DEAD_WHEEL(
            "Parallel dead wheel",
            "the parallel dead wheel",
            "",
            "counts_down_going_forward",
            "counts_up_going_forward",
            "Its count falls as the robot goes forward.",
            "Its count rises as the robot goes forward."),
    PERPENDICULAR_DEAD_WHEEL(
            "Perpendicular dead wheel",
            "the perpendicular dead wheel",
            "",
            "counts_down_going_left",
            "counts_up_going_left",
            "Its count falls as the robot goes left.",
            "Its count rises as the robot goes left.");

    private static final String ON_POSITIVE_POWER = " on positive power";

    private final String label;
    private final String called;
    private final String when;
    private final String asBuilt;
    private final String reversed;
    private final String asBuiltSays;
    private final String reversedSays;

    Mechanism(
            String label,
            String called,
            String when,
            String asBuilt,
            String reversed,
            String asBuiltSays,
            String reversedSays) {
        this.label = label;
        this.called = called;
        this.when = when;
        this.asBuilt = asBuilt;
        this.reversed = reversed;
        this.asBuiltSays = asBuiltSays;
        this.reversedSays = reversedSays;
    }

    public static Checked<Mechanism> named(String asked) {
        List<String> names = new ArrayList<>();
        for (Mechanism mechanism : values()) {
            if (mechanism.asked().equals(asked)) {
                return Checked.ok(mechanism);
            }
            names.add(mechanism.asked());
        }
        return Checked.rejected("a mechanism is " + String.join(", ", names) + ", not '" + asked + "'");
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String label() {
        return label;
    }

    public String way(boolean reversed) {
        return reversed ? this.reversed : asBuilt;
    }

    public Checked<Boolean> reversedIf(String way) {
        if (way.equals(asBuilt)) {
            return Checked.ok(false);
        }
        if (way.equals(reversed)) {
            return Checked.ok(true);
        }
        return Checked.rejected(called + " " + asBuilt + " or " + reversed + when + ", not '" + way + "'");
    }

    public String says(boolean reversed) {
        return reversed ? reversedSays : asBuiltSays;
    }

    public String said(boolean reversed) {
        return asked() + " " + spoken(way(reversed)) + when;
    }

    public String spoken(boolean reversed) {
        return spoken(way(reversed));
    }

    private static String spoken(String way) {
        return way.replace('_', ' ');
    }
}
