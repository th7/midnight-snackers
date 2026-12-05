package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class RevMotorTest {
    private static final String HD_HEX_SHEET = "REV-41-1291, HD Hex Motor, bare: 6000 rpm free, 0.105 N·m and 8.5 A at"
            + " stall on 12 V, 28 counts a turn at the motor, https://www.revrobotics.com/rev-41-1291/";
    private static final String CORE_HEX_SHEET = "REV-41-1300, Core Hex Motor, its 72:1 output as REV ships it: 125 rpm"
            + " free, 3.2 N·m and 4.4 A at stall on 12 V, 288 counts a turn at the output,"
            + " https://www.revrobotics.com/rev-41-1300/";
    private static final double RPM = 2 * StrictMath.PI / 60;

    @Test
    public void theHdHexRunsAsItsSheetSays() {
        assertEquals(HD_HEX_SHEET, 6000 * RPM, RevMotor.HD_HEX.freeRadiansPerSecond(), 1e-9);
        assertEquals(HD_HEX_SHEET, 0.105, RevMotor.HD_HEX.stallNewtonMetres(), 0);
        assertEquals(HD_HEX_SHEET, 8.5, RevMotor.HD_HEX.stallAmps(), 0);
        assertEquals(HD_HEX_SHEET, 28, RevMotor.HD_HEX.countsPerTurn(), 0);
    }

    @Test
    public void theCoreHexRunsAsItsSheetSaysAtTheOutputItShipsWith() {
        assertEquals(CORE_HEX_SHEET, 125 * RPM, RevMotor.CORE_HEX.freeRadiansPerSecond(), 1e-9);
        assertEquals(CORE_HEX_SHEET, 3.2, RevMotor.CORE_HEX.stallNewtonMetres(), 0);
        assertEquals(CORE_HEX_SHEET, 4.4, RevMotor.CORE_HEX.stallAmps(), 0);
        assertEquals(CORE_HEX_SHEET, 288, RevMotor.CORE_HEX.countsPerTurn(), 0);
    }

    @Test
    public void aMotorHeldStillGivesItsStallTorqueAndCurrentInProportionToTheVoltsAcrossIt() {
        assertEquals(0.105, RevMotor.HD_HEX.torque(12, 0), 1e-12);
        assertEquals(8.5, RevMotor.HD_HEX.amps(12, 0), 1e-12);
        assertEquals(1.6, RevMotor.CORE_HEX.torque(6, 0), 1e-12);
        assertEquals(-2.2, RevMotor.CORE_HEX.amps(-6, 0), 1e-12);
    }

    @Test
    public void aMotorAtItsFreeSpeedOnTwelveVoltsGivesNoTorqueAndDrawsNothing() {
        double free = RevMotor.HD_HEX.freeRadiansPerSecond();

        assertEquals(0, RevMotor.HD_HEX.torque(12, free), 1e-12);
        assertEquals(0, RevMotor.HD_HEX.amps(12, free), 1e-12);
        assertEquals(0.0525, RevMotor.HD_HEX.torque(12, free / 2), 1e-12);
    }

    @Test
    public void aMotorShortedAcrossItsTerminalsBrakesInProportionToItsSpeed() {
        double free = RevMotor.CORE_HEX.freeRadiansPerSecond();

        assertEquals(-1.6, RevMotor.CORE_HEX.torque(0, free / 2), 1e-12);
        assertEquals(2.2, RevMotor.CORE_HEX.amps(0, -free / 2), 1e-12);
    }

    @Test
    public void eachMotorIsNamedAsTheRigTabNamesIt() {
        assertEquals("REV HD Hex (bare)", RevMotor.HD_HEX.label());
        assertEquals("REV Core Hex", RevMotor.CORE_HEX.label());
        assertEquals(RevMotor.CORE_HEX, Valid.value(RevMotor.named("REV Core Hex")));
        assertEquals(
                "a motor is REV HD Hex (bare) or REV Core Hex, not 'NeveRest 40'",
                RevMotor.named("NeveRest 40").fold(motor -> "accepted " + motor, rule -> rule));
    }

    @Test
    public void eachMotorIsConfiguredAsTheSdkMotorTypeThatCountsItsShaft() {
        assertEquals(MotorType.ULTRAPLANETARY_HD_HEX, RevMotor.HD_HEX.configuredAs());
        assertEquals(MotorType.CORE_HEX, RevMotor.CORE_HEX.configuredAs());
        assertEquals("REV Robotics Core Hex Motor", MotorType.CORE_HEX.label());
        assertEquals(Turning.COUNTERCLOCKWISE, MotorType.CORE_HEX.declared());
        assertEquals(288 * 137 / 60.0, MotorType.CORE_HEX.freeTicksPerSecond(), 1e-9);
    }
}
