package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class MotorDriveTest {
    @Test
    public void aMotorIsDrivenAtItsPowerOfTheBatterysVolts() {
        assertEquals(MotorDrive.driven(6), MotorDrive.of(Power.clamped(0.5), ZeroPower.FLOAT, 12));
        assertEquals(MotorDrive.driven(-3), MotorDrive.of(Power.clamped(-0.25), ZeroPower.BRAKE, 12));
    }

    @Test
    public void aMotorAtZeroPowerCoastsWhenSetToFloatAndIsShortedToBrakeOtherwise() {
        assertEquals(MotorDrive.coasting(), MotorDrive.of(Power.none(), ZeroPower.FLOAT, 12));
        assertEquals(MotorDrive.driven(0), MotorDrive.of(Power.none(), ZeroPower.BRAKE, 12));
        assertEquals(MotorDrive.driven(0), MotorDrive.of(Power.none(), ZeroPower.UNKNOWN, 12));
    }
}
