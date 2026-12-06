package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class PositionServoTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final PulseRange SDK_DEFAULT = Valid.value(PulseRange.of(600, 2400));

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static PositionServo servo(TurnDirection direction, Object... pairs) {
        Map<PositionServoValue, Double> values = new EnumMap<>(PositionServoValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((PositionServoValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return Valid.value(PositionServo.of(values, Valid.value(DeviceName.of("wrist")), direction));
    }

    private static ServoSignal at(double position) {
        return Valid.value(ServoPort.unwritten().positioned(position, SDK_DEFAULT))
                .signal();
    }

    private static ServoSignal pulsed(double microseconds) {
        return Valid.value(ServoPort.unwritten().pulsed(microseconds)).signal();
    }

    private static PositionServo.State run(PositionServo servo, ServoSignal signal, double seconds) {
        PositionServo.State state = servo.start();
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            state = servo.step(state, signal, LOOP);
        }
        return state;
    }

    @Test
    public void aServoByDefaultSlewsSixtyDegreesInPointOneSixEightSecondsFromLevel() {
        PositionServo servo = servo(TurnDirection.COUNTERCLOCKWISE);

        assertEquals(0.168, servo.value(PositionServoValue.SLEW), 0);
        assertEquals(0, servo.value(PositionServoValue.START), 0);
        assertEquals(0, servo.start().degrees(), 0);
        assertEquals("slew_s_per_60deg", PositionServoValue.SLEW.asked());
        assertEquals("start_deg", PositionServoValue.START.asked());
        assertEquals(
                "Start angle is from -135.0 to 135.0 deg, not 140.0",
                rejection(PositionServo.of(
                        Map.of(PositionServoValue.START, 140.0),
                        Valid.value(DeviceName.of("wrist")),
                        TurnDirection.COUNTERCLOCKWISE)));
    }

    @Test
    public void fiveHundredToTwentyFiveHundredMicrosecondsTurnItsHornFromMinusToPlusOneHundredThirtyFiveDegrees() {
        PositionServo servo = servo(TurnDirection.COUNTERCLOCKWISE);

        assertEquals(-135, run(servo, pulsed(500), 1).degrees(), 1e-9);
        assertEquals(135, run(servo, pulsed(2500), 1).degrees(), 1e-9);
        assertEquals(135, run(servo, pulsed(2700), 1).degrees(), 1e-9);
    }

    @Test
    public void positionOneHalfThroughTheSdksRangeStandsItsHornLevel() {
        PositionServo servo = servo(TurnDirection.COUNTERCLOCKWISE, PositionServoValue.START, -90);

        PositionServo.State state = run(servo, at(0.5), 1);

        assertEquals(0, state.degrees(), 1e-9);
        assertEquals(0, state.commandedDegrees(), 1e-9);
    }

    @Test
    public void itSlewsTowardItsCommandAtItsRate() {
        PositionServo servo = servo(TurnDirection.COUNTERCLOCKWISE, PositionServoValue.SLEW, 0.2);

        PositionServo.State state = run(servo, at(1), 0.1);

        assertEquals(30, state.degrees(), 1e-9);
        assertEquals(121.5, state.commandedDegrees(), 1e-9);
    }

    @Test
    public void aClockwiseServoTurnsItsHornTheOtherWayFromItsStart() {
        PositionServo servo = servo(TurnDirection.CLOCKWISE, PositionServoValue.START, 20);

        assertEquals(20, servo.start().degrees(), 1e-9);
        assertEquals(-121.5, run(servo, at(1), 1).degrees(), 1e-9);
        assertEquals(-121.5, run(servo, at(1), 1).commandedDegrees(), 1e-9);
    }

    @Test
    public void withNoPulseItHoldsWhereItIsAndIsCommandedNowhereElse() {
        PositionServo servo = servo(TurnDirection.COUNTERCLOCKWISE, PositionServoValue.START, 45);

        PositionServo.State state = run(servo, ServoSignal.none(), 1);

        assertEquals(45, state.degrees(), 1e-9);
        assertEquals(45, state.commandedDegrees(), 1e-9);
    }
}
