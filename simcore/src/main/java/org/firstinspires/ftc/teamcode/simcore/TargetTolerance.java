package org.firstinspires.ftc.teamcode.simcore;

public final class TargetTolerance {
    public static final int MOST_TICKS = 65535;
    private static final int SDK_DEFAULT_TICKS = 5;

    private final int ticks;

    private TargetTolerance(int ticks) {
        this.ticks = ticks;
    }

    public static Checked<TargetTolerance> of(int ticks) {
        if (ticks < 0 || ticks > MOST_TICKS) {
            return Checked.rejected(
                    "a target position's tolerance is from 0 to " + MOST_TICKS + " ticks, not " + ticks);
        }
        return Checked.ok(new TargetTolerance(ticks));
    }

    public static TargetTolerance sdkDefault() {
        return new TargetTolerance(SDK_DEFAULT_TICKS);
    }

    public int ticks() {
        return ticks;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof TargetTolerance that && ticks == that.ticks;
    }

    @Override
    public int hashCode() {
        return Integer.hashCode(ticks);
    }

    @Override
    public String toString() {
        return ticks + " ticks";
    }
}
