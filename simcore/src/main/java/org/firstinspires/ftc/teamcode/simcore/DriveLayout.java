package org.firstinspires.ftc.teamcode.simcore;

import java.util.List;

public enum DriveLayout {
    MECANUM(MechanismKind.MECANUM),
    TANK(MechanismKind.TANK);

    private final MechanismKind kind;

    DriveLayout(MechanismKind kind) {
        this.kind = kind;
    }

    public MechanismKind kind() {
        return kind;
    }

    public List<DriveSlot> needed() {
        return switch (this) {
            case MECANUM ->
                List.of(DriveSlot.LEFT_FRONT, DriveSlot.RIGHT_FRONT, DriveSlot.LEFT_BACK, DriveSlot.RIGHT_BACK);
            case TANK -> List.of(DriveSlot.LEFT, DriveSlot.RIGHT);
        };
    }

    public List<DriveSlot> optional() {
        return switch (this) {
            case MECANUM -> List.of();
            case TANK -> List.of(DriveSlot.LEFT_SECOND, DriveSlot.RIGHT_SECOND);
        };
    }

    public boolean holds(DriveSlot slot) {
        return needed().contains(slot) || optional().contains(slot);
    }
}
