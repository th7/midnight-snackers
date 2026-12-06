package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

public final class DrivetrainForm {
    public sealed interface Text {
        String key();

        String label();

        String says();

        String byDefaultIn(Map<String, String> texts);

        record Named(String key, String label, String says, String byDefault) implements Text {
            @Override
            public String byDefaultIn(Map<String, String> texts) {
                return byDefault;
            }
        }

        record Chosen(String key, String label, String says, List<MechanismKind.Direction> choices, String byDefault)
                implements Text {
            @Override
            public String byDefaultIn(Map<String, String> texts) {
                return byDefault;
            }
        }

        record Port(String key, String label, String says, List<String> motors, String byDefault) implements Text {
            @Override
            public String byDefaultIn(Map<String, String> texts) {
                return texts.getOrDefault(byDefault, "");
            }
        }
    }

    public record Group(String key, String label, String says, List<Text> texts, List<MechanismValue> values) {
        public List<String> keys() {
            List<String> keys = new ArrayList<>();
            for (Text text : texts) {
                keys.add(text.key());
            }
            for (MechanismValue value : values) {
                keys.add(value.asked());
            }
            return keys;
        }
    }

    private DrivetrainForm() {}

    public static List<Text> texts(DriveLayout layout) {
        List<MechanismKind.Direction> motors = new ArrayList<>();
        for (RevMotor motor : RevMotor.values()) {
            motors.add(new MechanismKind.Direction(motor.label(), motor.label()));
        }
        List<Text> texts = new ArrayList<>();
        texts.add(new Text.Named(RigFile.NAME, "Name", "What the rig calls this mechanism.", ""));
        texts.add(new Text.Chosen(
                RigFile.MOTOR,
                "Motor",
                "The motor turning each wheel, as its maker's sheet gives it.",
                motors,
                RevMotor.HD_HEX.label()));
        for (DriveSlot slot : layout.needed()) {
            texts.addAll(wheel(slot));
        }
        return texts;
    }

    public static List<Group> groups(DriveLayout layout) {
        List<Group> groups = new ArrayList<>();
        for (DriveSlot slot : layout.optional()) {
            groups.add(new Group(
                    slot.asked(),
                    slot.label() + " motor",
                    "A " + slot.label().toLowerCase(Locale.ROOT) + " motor beside the first, driving the same wheels.",
                    wheel(slot),
                    List.of()));
        }
        List<MechanismKind.Direction> faces = new ArrayList<>();
        for (Facing facing : Facing.values()) {
            faces.add(new MechanismKind.Direction(facing.name(), facing.name().toLowerCase(Locale.ROOT)));
        }
        groups.add(new Group(
                RigImu.NAME,
                "IMU",
                "The hub's IMU, which the code reads the drivetrain's heading and turn rate from.",
                List.of(
                        new Text.Named(
                                RigImu.NAME,
                                "IMU configured as",
                                "The name the code asks the hardware map for the IMU by.",
                                "imu"),
                        new Text.Chosen(
                                RigImu.LOGO,
                                "Hub's logo faces",
                                "Which way the REV logo on the hub faces on the drivetrain.",
                                faces,
                                Facing.RIGHT.name()),
                        new Text.Chosen(
                                RigImu.USB,
                                "Hub's USB faces",
                                "Which way the hub's USB ports face on the drivetrain.",
                                faces,
                                Facing.UP.name())),
                List.of()));
        List<String> motors = new ArrayList<>();
        for (DriveSlot slot : DriveSlot.values()) {
            if (layout.holds(slot)) {
                motors.add(slot.asked());
            }
        }
        for (DeadWheelPlace place : DeadWheelPlace.values()) {
            List<MechanismKind.Direction> counts = new ArrayList<>();
            for (DeadWheelCount count : DeadWheelCount.values()) {
                counts.add(new MechanismKind.Direction(count.asked(), place.says(count)));
            }
            String called = place.label().toLowerCase(Locale.ROOT);
            groups.add(new Group(
                    place.asked(),
                    place.label(),
                    "An unpowered wheel whose encoder the code reads on one of the drivetrain's motor ports.",
                    List.of(
                            new Text.Port(
                                    place.key(DeadWheelPlace.PORT),
                                    "Read on",
                                    "The motor whose encoder port the " + called + " is plugged into.",
                                    List.copyOf(motors),
                                    place.portByDefault(layout).asked()),
                            new Text.Chosen(
                                    place.key(DeadWheelPlace.DIRECTION),
                                    "Counts",
                                    "Which way the " + called + "'s count goes.",
                                    counts,
                                    DeadWheelCount.COUNTS_DOWN.asked())),
                    List.of(DeadWheelValue.inPerTick(place), DeadWheelValue.offset(place))));
        }
        return groups;
    }

    private static List<Text> wheel(DriveSlot slot) {
        String called = slot.label().toLowerCase(Locale.ROOT);
        List<MechanismKind.Direction> ways = new ArrayList<>();
        for (DriveDirection direction : DriveDirection.values()) {
            ways.add(new MechanismKind.Direction(direction.asked(), direction.says()));
        }
        return List.of(
                new Text.Named(
                        slot.asked(),
                        slot.label(),
                        "The name the code asks the hardware map for the " + called + " motor by.",
                        slot.nameByDefault()),
                new Text.Chosen(
                        slot.directionAsked(),
                        slot.label() + " on positive power",
                        "Which way the " + called + " wheel drives on positive power.",
                        ways,
                        slot.directionByDefault().asked()));
    }
}
