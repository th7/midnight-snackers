package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public final class Rig {
    private final List<Mechanism> mechanisms;

    public enum DeviceKind {
        MOTOR,
        TOUCH_SENSOR,
        IMU
    }

    public record Device(DeviceName name, DeviceKind kind) {}

    public record Motor(DeviceName name, RevMotor motor) {}

    public sealed interface Mechanism permits ArmMechanism, LiftMechanism, DrivetrainMechanism {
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

    private Rig(List<Mechanism> mechanisms) {
        this.mechanisms = mechanisms;
    }

    public static Checked<Rig> of(List<Mechanism> mechanisms) {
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
        return Checked.ok(new Rig(List.copyOf(mechanisms)));
    }

    public List<Mechanism> mechanisms() {
        return mechanisms;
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
            return Rig.of(more);
        });
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Rig that && mechanisms.equals(that.mechanisms);
    }

    @Override
    public int hashCode() {
        return mechanisms.hashCode();
    }

    @Override
    public String toString() {
        return "a rig of " + mechanisms;
    }
}
