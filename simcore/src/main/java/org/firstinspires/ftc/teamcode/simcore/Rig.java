package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public final class Rig {
    private final List<Mechanism> mechanisms;
    private final RigConditions conditions;

    public enum DeviceKind {
        MOTOR,
        TOUCH_SENSOR,
        SERVO,
        CONTINUOUS_SERVO,
        IMU
    }

    public record Device(DeviceName name, DeviceKind kind) {}

    public record Motor(DeviceName name, RevMotor motor) {}

    public sealed interface Mechanism
            permits ArmMechanism,
                    LiftMechanism,
                    RollerMechanism,
                    ServoMechanism,
                    ContinuousServoMechanism,
                    DrivetrainMechanism {
        MechanismName name();

        List<Motor> motors();

        LimitSwitches switches();

        default List<Device> devices() {
            List<Device> devices = new ArrayList<>();
            for (Motor motor : motors()) {
                devices.add(new Device(motor.name(), DeviceKind.MOTOR));
            }
            for (LimitSwitches.Switch each : switches().each()) {
                devices.add(new Device(each.name(), DeviceKind.TOUCH_SENSOR));
            }
            return devices;
        }
    }

    public record ArmMechanism(MechanismName name, Arm arm, LimitSwitches switches) implements Mechanism {
        public ArmMechanism(MechanismName name, Arm arm) {
            this(name, arm, LimitSwitches.none());
        }

        @Override
        public List<Motor> motors() {
            return List.of(new Motor(arm.motorName(), arm.motor()));
        }
    }

    public record LiftMechanism(MechanismName name, Lift lift, LimitSwitches switches) implements Mechanism {
        public LiftMechanism(MechanismName name, Lift lift) {
            this(name, lift, LimitSwitches.none());
        }

        @Override
        public List<Motor> motors() {
            return List.of(new Motor(lift.motorName(), lift.motor()));
        }
    }

    public record RollerMechanism(MechanismName name, Roller roller) implements Mechanism {
        @Override
        public List<Motor> motors() {
            return List.of(new Motor(roller.motorName(), roller.motor()));
        }

        @Override
        public LimitSwitches switches() {
            return LimitSwitches.none();
        }
    }

    public record ServoMechanism(MechanismName name, PositionServo servo) implements Mechanism {
        @Override
        public List<Motor> motors() {
            return List.of();
        }

        @Override
        public LimitSwitches switches() {
            return LimitSwitches.none();
        }

        @Override
        public List<Device> devices() {
            return List.of(new Device(servo.servoName(), DeviceKind.SERVO));
        }
    }

    public record ContinuousServoMechanism(MechanismName name, ContinuousServo servo) implements Mechanism {
        @Override
        public List<Motor> motors() {
            return List.of();
        }

        @Override
        public LimitSwitches switches() {
            return LimitSwitches.none();
        }

        @Override
        public List<Device> devices() {
            return List.of(new Device(servo.servoName(), DeviceKind.CONTINUOUS_SERVO));
        }
    }

    public record DrivetrainMechanism(MechanismName name, RigDrivetrain drivetrain) implements Mechanism {
        @Override
        public List<Motor> motors() {
            List<Motor> motors = new ArrayList<>();
            for (DriveMotor one : drivetrain.motors()) {
                motors.add(new Motor(one.name(), drivetrain.motor()));
            }
            return motors;
        }

        @Override
        public LimitSwitches switches() {
            return LimitSwitches.none();
        }

        @Override
        public List<Device> devices() {
            List<Device> devices = new ArrayList<>();
            for (Motor motor : motors()) {
                devices.add(new Device(motor.name(), DeviceKind.MOTOR));
            }
            drivetrain.imu().ifPresent(imu -> devices.add(new Device(imu.name(), DeviceKind.IMU)));
            return devices;
        }
    }

    private Rig(List<Mechanism> mechanisms, RigConditions conditions) {
        this.mechanisms = mechanisms;
        this.conditions = conditions;
    }

    public static Checked<Rig> of(List<Mechanism> mechanisms) {
        return of(mechanisms, RigConditions.defaults());
    }

    public static Checked<Rig> of(List<Mechanism> mechanisms, RigConditions conditions) {
        Set<MechanismName> names = new HashSet<>();
        Map<DeviceName, MechanismName> devices = new HashMap<>();
        MechanismName drivetrain = null;
        for (Mechanism mechanism : mechanisms) {
            if (!names.add(mechanism.name())) {
                return Checked.rejected("two mechanisms are named '" + mechanism.name() + "'");
            }
            if (mechanism instanceof DrivetrainMechanism) {
                if (drivetrain != null) {
                    return Checked.rejected(
                            "a rig holds one drivetrain at most, not two: " + drivetrain + " and " + mechanism.name());
                }
                drivetrain = mechanism.name();
            }
            for (Device device : mechanism.devices()) {
                MechanismName already = devices.putIfAbsent(device.name(), mechanism.name());
                if (already != null) {
                    return Checked.rejected("two devices are named '" + device.name() + "', in " + already + " and in "
                            + mechanism.name());
                }
            }
        }
        MechanismName sharing = devices.get(conditions.voltageSensor());
        if (sharing != null) {
            return Checked.rejected("two devices are named '" + conditions.voltageSensor() + "', in " + sharing
                    + " and in the rig's voltage sensor");
        }
        return Checked.ok(new Rig(List.copyOf(mechanisms), conditions));
    }

    public List<Mechanism> mechanisms() {
        return mechanisms;
    }

    public RigConditions conditions() {
        return conditions;
    }

    public Checked<Rig> withConditions(RigConditions changed) {
        return of(mechanisms, changed);
    }

    public List<Device> devices() {
        List<Device> devices = new ArrayList<>();
        for (Mechanism mechanism : mechanisms) {
            devices.addAll(mechanism.devices());
        }
        return devices;
    }

    public Checked<Rig> adding(MechanismKind kind) {
        Set<String> taken = new HashSet<>();
        for (Mechanism mechanism : mechanisms) {
            taken.add(mechanism.name().name());
        }
        for (Device device : devices()) {
            taken.add(device.name().name());
        }
        taken.add(conditions.voltageSensor().name());
        String name = kind.nameByDefault();
        int number = 1;
        while (taken.contains(name) && number <= taken.size()) {
            number++;
            name = kind.nameByDefault() + number;
        }
        String free = name;
        Checked<Mechanism> added =
                switch (kind) {
                    case ARM ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(motorName -> Arm.of(
                                                RevMotor.HD_HEX, new HashMap<>(), motorName, RaiseDirection.RAISES))
                                        .map(arm -> new ArmMechanism(mechanismName, arm)));
                    case LIFT ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(motorName -> Lift.of(
                                                RevMotor.HD_HEX, new HashMap<>(), motorName, RaiseDirection.RAISES))
                                        .map(lift -> new LiftMechanism(mechanismName, lift)));
                    case ROLLER ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(motorName -> Roller.of(
                                                RevMotor.HD_HEX,
                                                new HashMap<>(),
                                                motorName,
                                                TurnDirection.COUNTERCLOCKWISE))
                                        .map(roller -> new RollerMechanism(mechanismName, roller)));
                    case SERVO ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(servoName -> PositionServo.of(
                                                new HashMap<>(), servoName, TurnDirection.COUNTERCLOCKWISE))
                                        .map(servo -> new ServoMechanism(mechanismName, servo)));
                    case CONTINUOUS_SERVO ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(servoName -> ContinuousServo.of(
                                                new HashMap<>(), servoName, TurnDirection.COUNTERCLOCKWISE))
                                        .map(servo -> new ContinuousServoMechanism(mechanismName, servo)));
                    case MECANUM ->
                        MechanismName.of(free)
                                .map(mechanismName -> new DrivetrainMechanism(
                                        mechanismName, RigDrivetrain.byDefault(DriveLayout.MECANUM)));
                    case TANK ->
                        MechanismName.of(free)
                                .map(mechanismName -> new DrivetrainMechanism(
                                        mechanismName, RigDrivetrain.byDefault(DriveLayout.TANK)));
                };
        return added.then(mechanism -> {
            List<Mechanism> more = new ArrayList<>(mechanisms);
            more.add(mechanism);
            return Rig.of(more, conditions);
        });
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Rig that && mechanisms.equals(that.mechanisms) && conditions.equals(that.conditions);
    }

    @Override
    public int hashCode() {
        return mechanisms.hashCode() * 31 + conditions.hashCode();
    }

    @Override
    public String toString() {
        return "a rig of " + mechanisms + (conditions.asBuilt() ? "" : " in " + conditions);
    }
}
