package org.firstinspires.ftc.teamcode.simcore;

public final class RigName {
    public static final int LONGEST = 64;

    private final String name;

    private RigName(String name) {
        this.name = name;
    }

    public static Checked<RigName> of(String name) {
        boolean first = true;
        boolean fits = !name.isEmpty() && name.length() <= LONGEST;
        char[] chars = name.toCharArray();
        for (char c : chars) {
            boolean letterOrDigit = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
            fits &= letterOrDigit || (!first && (c == '-' || c == '_'));
            first = false;
        }
        if (!fits) {
            return Checked.rejected("a rig's name is 1 to " + LONGEST
                    + " letters, digits, - and _, starting with a letter or digit, not '" + name + "'");
        }
        return Checked.ok(new RigName(name));
    }

    public String name() {
        return name;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof RigName that && name.equals(that.name);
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
