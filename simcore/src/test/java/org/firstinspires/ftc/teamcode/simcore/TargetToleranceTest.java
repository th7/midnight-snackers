package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TargetToleranceTest {
    private static final String SDK_TOLERANCE =
            "the SDK's LynxSetMotorTargetPositionCommand (Hardware 11.2.1) takes a tolerance from 0 to 65535,"
                    + " and LynxConstants.DEFAULT_TARGET_POSITION_TOLERANCE is 5";

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    @Test
    public void aToleranceIsFromNoneToWhatTheHubCarries() {
        assertEquals(SDK_TOLERANCE, 0, Valid.value(TargetTolerance.of(0)).ticks());
        assertEquals(
                SDK_TOLERANCE, 65535, Valid.value(TargetTolerance.of(65535)).ticks());
        assertEquals(
                SDK_TOLERANCE,
                "a target position's tolerance is from 0 to 65535 ticks, not -1",
                rejection(TargetTolerance.of(-1)));
        assertEquals(
                SDK_TOLERANCE,
                "a target position's tolerance is from 0 to 65535 ticks, not 65536",
                rejection(TargetTolerance.of(65536)));
    }

    @Test
    public void theSdksDefaultToleranceIsFiveTicks() {
        assertEquals(SDK_TOLERANCE, 5, TargetTolerance.sdkDefault().ticks());
    }
}
