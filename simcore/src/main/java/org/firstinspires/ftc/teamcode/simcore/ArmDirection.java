package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum ArmDirection {
    RAISES("Positive power raises the arm, with the motor's direction left forward."),
    LOWERS("Positive power lowers the arm, with the motor's direction left forward.");

    private final String says;

    ArmDirection(String says) {
        this.says = says;
    }

    public static Checked<ArmDirection> named(String asked) {
        List<String> names = new ArrayList<>();
        for (ArmDirection direction : values()) {
            if (direction.asked().equals(asked)) {
                return Checked.ok(direction);
            }
            names.add(direction.asked());
        }
        return Checked.rejected("an arm's direction is " + String.join(" or ", names) + ", not '" + asked + "'");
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
