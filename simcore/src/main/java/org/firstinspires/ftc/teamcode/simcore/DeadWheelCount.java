package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum DeadWheelCount {
    COUNTS_UP,
    COUNTS_DOWN;

    public static Checked<DeadWheelCount> named(String asked) {
        List<String> names = new ArrayList<>();
        for (DeadWheelCount counts : values()) {
            if (counts.asked().equals(asked)) {
                return Checked.ok(counts);
            }
            names.add(counts.asked());
        }
        return Checked.rejected("a dead wheel " + String.join(" or ", names) + ", not '" + asked + "'");
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public DeadWheelCount reversed() {
        return this == COUNTS_UP ? COUNTS_DOWN : COUNTS_UP;
    }

    Sense sense() {
        return this == COUNTS_UP ? Sense.FORWARD : Sense.REVERSE;
    }
}
