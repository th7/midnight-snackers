package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum MechanismKind {
    ARM("Arm", "One motor through a gear ratio turns a mass about a pivot, against gravity, between two hard stops."),
    LIFT(
            "Lift",
            "One motor through a gear ratio winds a spool that raises a carriage against gravity, between two hard"
                    + " stops."),
    MECANUM(
            "Mecanum drivetrain",
            "Four motors, each through a gear ratio, turn four mecanum wheels that drive, strafe and turn it on an"
                    + " endless floor."),
    TANK(
            "Tank drivetrain",
            "One or two motors a side, through a gear ratio, turn the wheels of each side to drive and turn it on an"
                    + " endless floor.");

    private final String label;
    private final String says;

    MechanismKind(String label, String says) {
        this.label = label;
        this.says = says;
    }

    public static Checked<MechanismKind> named(String asked) {
        List<String> names = new ArrayList<>();
        for (MechanismKind kind : values()) {
            if (kind.asked().equals(asked)) {
                return Checked.ok(kind);
            }
            names.add(kind.asked());
        }
        return Checked.rejected("a mechanism's kind is " + String.join(", ", names) + ", not '" + asked + "'");
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String nameByDefault() {
        return drivetrain() ? "drivetrain" : asked();
    }

    public String label() {
        return label;
    }

    public boolean drivetrain() {
        return this == MECANUM || this == TANK;
    }

    public String says() {
        return says;
    }
}
