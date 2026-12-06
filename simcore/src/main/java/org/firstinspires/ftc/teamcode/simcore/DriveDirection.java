package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum DriveDirection {
    DRIVES_FORWARD("Positive power drives its wheel forward, with the motor's direction left forward."),
    DRIVES_BACKWARD("Positive power drives its wheel backward, with the motor's direction left forward.");

    private final String says;

    DriveDirection(String says) {
        this.says = says;
    }

    public static Checked<DriveDirection> named(String asked) {
        List<String> names = new ArrayList<>();
        for (DriveDirection direction : values()) {
            if (direction.asked().equals(asked)) {
                return Checked.ok(direction);
            }
            names.add(direction.asked());
        }
        return Checked.rejected("a wheel's direction is " + String.join(" or ", names) + ", not '" + asked + "'");
    }

    public static DriveDirection of(Sense drives) {
        return drives == Sense.FORWARD ? DRIVES_FORWARD : DRIVES_BACKWARD;
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String says() {
        return says;
    }

    public DriveDirection reversed() {
        return this == DRIVES_FORWARD ? DRIVES_BACKWARD : DRIVES_FORWARD;
    }

    double sign() {
        return this == DRIVES_FORWARD ? 1 : -1;
    }
}
