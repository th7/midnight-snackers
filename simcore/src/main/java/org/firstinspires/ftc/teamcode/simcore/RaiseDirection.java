package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum RaiseDirection {
    RAISES("Positive power raises it, with the motor's direction left forward."),
    LOWERS("Positive power lowers it, with the motor's direction left forward.");

    private final String says;

    RaiseDirection(String says) {
        this.says = says;
    }

    public static Checked<RaiseDirection> named(String asked) {
        List<String> names = new ArrayList<>();
        for (RaiseDirection direction : values()) {
            if (direction.asked().equals(asked)) {
                return Checked.ok(direction);
            }
            names.add(direction.asked());
        }
        return Checked.rejected("a direction is " + String.join(" or ", names) + ", not '" + asked + "'");
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String says() {
        return says;
    }

    double sign() {
        return this == RAISES ? 1 : -1;
    }
}
