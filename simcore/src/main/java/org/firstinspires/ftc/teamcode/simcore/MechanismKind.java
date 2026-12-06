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
    ROLLER("Roller", "One motor through a gear ratio spins a disc with no stops."),
    SERVO(
            "Servo",
            "A REV Smart Robot Servo in angular mode, which the code drives as a Servo: 500 to 2500 microseconds turn"
                    + " its horn from -135 to +135 degrees, slewing at its rate."),
    CONTINUOUS_SERVO(
            "Continuous servo",
            "A REV Smart Robot Servo in continuous mode, which the code drives as a CRServo: 1500 microseconds holds it"
                    + " still and 2500 turn it at full speed."),

    MECANUM(
            "Mecanum drivetrain",
            "Four motors, each through a gear ratio, turn four mecanum wheels that drive, strafe and turn it on an"
                    + " endless floor."),
    TANK(
            "Tank drivetrain",
            "One or two motors a side, through a gear ratio, turn the wheels of each side to drive and turn it on an"
                    + " endless floor.");

    public record Direction(String asked, String says) {}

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

    public List<MechanismValue> settings() {
        MechanismValue[] each =
                switch (this) {
                    case ARM -> ArmValue.values();
                    case LIFT -> LiftValue.values();
                    case ROLLER -> RollerValue.values();
                    case SERVO -> PositionServoValue.values();
                    case CONTINUOUS_SERVO -> ContinuousServoValue.values();
                    case MECANUM, TANK -> DriveValue.values();
                };
        List<MechanismValue> settings = new ArrayList<>();
        for (MechanismValue value : each) {
            settings.add(value);
        }
        return settings;
    }

    public boolean turnedByAMotor() {
        return switch (this) {
            case ARM, LIFT, ROLLER, MECANUM, TANK -> true;
            case SERVO, CONTINUOUS_SERVO -> false;
        };
    }

    public boolean stopsAtLimitSwitches() {
        return switch (this) {
            case ARM, LIFT -> true;
            case ROLLER, SERVO, CONTINUOUS_SERVO, MECANUM, TANK -> false;
        };
    }

    public List<Direction> directions() {
        List<Direction> directions = new ArrayList<>();
        switch (this) {
            case ARM, LIFT -> {
                for (RaiseDirection direction : RaiseDirection.values()) {
                    directions.add(new Direction(direction.asked(), direction.says()));
                }
            }
            case ROLLER, SERVO, CONTINUOUS_SERVO -> {
                for (TurnDirection direction : TurnDirection.values()) {
                    directions.add(new Direction(direction.asked(), direction.says()));
                }
            }
            case MECANUM, TANK -> {
                for (DriveDirection direction : DriveDirection.values()) {
                    directions.add(new Direction(direction.asked(), direction.says()));
                }
            }
        }
        return directions;
    }
}
