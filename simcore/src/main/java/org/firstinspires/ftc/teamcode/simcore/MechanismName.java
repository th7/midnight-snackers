package org.firstinspires.ftc.teamcode.simcore;

public final class MechanismName {
    private final String name;

    private MechanismName(String name) {
        this.name = name;
    }

    public static Checked<MechanismName> of(String name) {
        if (name.isBlank()) {
            return Checked.rejected("a mechanism's name is not blank, not '" + name + "'");
        }
        if (!name.strip().equals(name)) {
            return Checked.rejected("a mechanism's name has no space around it, not '" + name + "'");
        }
        return Checked.ok(new MechanismName(name));
    }

    public String name() {
        return name;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof MechanismName that && name.equals(that.name);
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
