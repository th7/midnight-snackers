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
        MOTOR
    }

    public record Device(DeviceName name, DeviceKind kind) {}

    public sealed interface Mechanism permits ArmMechanism {
        MechanismName name();

        List<Device> devices();
    }

    public record ArmMechanism(MechanismName name, Arm arm) implements Mechanism {
        @Override
        public List<Device> devices() {
            return List.of(new Device(arm.motorName(), DeviceKind.MOTOR));
        }
    }

    private Rig(List<Mechanism> mechanisms) {
        this.mechanisms = mechanisms;
    }

    public static Checked<Rig> of(List<Mechanism> mechanisms) {
        Set<MechanismName> names = new HashSet<>();
        Map<DeviceName, MechanismName> devices = new HashMap<>();
        for (Mechanism mechanism : mechanisms) {
            if (!names.add(mechanism.name())) {
                return Checked.rejected("two mechanisms are named '" + mechanism.name() + "'");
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
        String name = kind.asked();
        int number = 1;
        while (taken.contains(name) && number <= taken.size()) {
            number++;
            name = kind.asked() + number;
        }
        String free = name;
        Checked<Mechanism> added =
                switch (kind) {
                    case ARM ->
                        MechanismName.of(free)
                                .then(mechanismName -> DeviceName.of(free)
                                        .then(motorName -> Arm.of(
                                                RevMotor.HD_HEX, new HashMap<>(), motorName, ArmDirection.RAISES))
                                        .map(arm -> new ArmMechanism(mechanismName, arm)));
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
