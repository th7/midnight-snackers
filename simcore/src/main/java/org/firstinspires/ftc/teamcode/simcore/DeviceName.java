package org.firstinspires.ftc.teamcode.simcore;

public final class DeviceName {
    public static final String CONTROL_HUB = "Control Hub";

    private final String name;

    private DeviceName(String name) {
        this.name = name;
    }

    public static Checked<DeviceName> of(String name) {
        if (name.isBlank()) {
            return Checked.rejected("a device's name is not blank, not '" + name + "'");
        }
        if (!name.strip().equals(name)) {
            return Checked.rejected("a device's name has no space around it, not '" + name + "'");
        }
        return Checked.ok(new DeviceName(name));
    }

    public static DeviceName controlHub() {
        return new DeviceName(CONTROL_HUB);
    }

    public String name() {
        return name;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof DeviceName that && name.equals(that.name);
    }

    @Override
    public int hashCode() {
        return name.hashCode();
    }

    @Override
    public String toString() {
        return name;
    }
}
