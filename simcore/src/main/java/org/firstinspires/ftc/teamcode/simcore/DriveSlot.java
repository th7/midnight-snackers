package org.firstinspires.ftc.teamcode.simcore;

import java.util.Locale;

public enum DriveSlot {
    LEFT_FRONT("Left front", "leftFront", Wheel.LEFT_FRONT.drives(Directions.reginalds()), -1, -1),
    RIGHT_FRONT("Right front", "rightFront", Wheel.RIGHT_FRONT.drives(Directions.reginalds()), 1, 1),
    LEFT_BACK("Left back", "leftBack", Wheel.LEFT_BACK.drives(Directions.reginalds()), -1, 1),
    RIGHT_BACK("Right back", "rightBack", Wheel.RIGHT_BACK.drives(Directions.reginalds()), 1, -1),
    LEFT("Left", "left", Sense.REVERSE, -1, 0),
    LEFT_SECOND("Second left", "left2", Sense.REVERSE, -1, 0),
    RIGHT("Right", "right", Sense.FORWARD, 1, 0),
    RIGHT_SECOND("Second right", "right2", Sense.FORWARD, 1, 0);

    private final String label;
    private final String byDefault;
    private final Sense drivesByDefault;
    private final int side;
    private final int strafes;

    DriveSlot(String label, String byDefault, Sense drivesByDefault, int side, int strafes) {
        this.label = label;
        this.byDefault = byDefault;
        this.drivesByDefault = drivesByDefault;
        this.side = side;
        this.strafes = strafes;
    }

    public String asked() {
        return name().toLowerCase(Locale.ROOT);
    }

    public String directionAsked() {
        return asked() + "_direction";
    }

    public String label() {
        return label;
    }

    public String nameByDefault() {
        return byDefault;
    }

    public DriveDirection directionByDefault() {
        return DriveDirection.of(drivesByDefault);
    }

    int side() {
        return side;
    }

    int strafes() {
        return strafes;
    }
}
