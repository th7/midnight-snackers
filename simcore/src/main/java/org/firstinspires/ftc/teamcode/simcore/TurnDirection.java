package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public enum TurnDirection {
    COUNTERCLOCKWISE("Counterclockwise, as its tile draws it."),
    CLOCKWISE("Clockwise, as its tile draws it.");

    private final String says;

    TurnDirection(String says) {
        this.says = says;
    }

    public static Checked<TurnDirection> named(String asked) {
        List<String> names = new ArrayList<>();
        for (TurnDirection direction : values()) {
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
        return this == COUNTERCLOCKWISE ? 1 : -1;
    }
}
