package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class ContinuousServoTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static ContinuousServo servo(TurnDirection direction, Object... pairs) {
        Map<ContinuousServoValue, Double> values = new EnumMap<>(ContinuousServoValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((ContinuousServoValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return Valid.value(ContinuousServo.of(values, Valid.value(DeviceName.of("spinner")), direction));
    }

    private static ServoSignal pulsed(double microseconds) {
        return Valid.value(ServoPort.unwritten().pulsed(microseconds)).signal();
    }

    @Test
    public void aContinuousServoByDefaultTurnsSixtyRpmAtFullSpeed() {
        ContinuousServo servo = servo(TurnDirection.COUNTERCLOCKWISE);

        assertEquals(60, servo.value(ContinuousServoValue.FULL_SPEED), 0);
        assertEquals("full_speed_rpm", ContinuousServoValue.FULL_SPEED.asked());
        assertEquals(0, servo.start().degrees(), 0);
        assertEquals(0, servo.start().rpm(), 0);
        assertEquals(
                "Full speed is from 1.0 to 300.0 rpm, not 0.0",
                rejection(ContinuousServo.of(
                        Map.of(ContinuousServoValue.FULL_SPEED, 0.0),
                        Valid.value(DeviceName.of("spinner")),
                        TurnDirection.COUNTERCLOCKWISE)));
    }

    @Test
    public void fifteenHundredMicrosecondsHoldItStillAndTwentyFourHundredTurnItAtNineTenthsOfFullSpeed() {
        ContinuousServo servo = servo(TurnDirection.COUNTERCLOCKWISE, ContinuousServoValue.FULL_SPEED, 100);

        assertEquals(0, servo.step(servo.start(), pulsed(1500), LOOP).rpm(), 1e-9);
        ContinuousServo.State turning = servo.step(servo.start(), pulsed(2400), LOOP);
        assertEquals(90, turning.rpm(), 1e-9);
        assertEquals(10.8, turning.degrees(), 1e-9);
        assertEquals(2400, turning.pulse(), 0);
        assertEquals(-50, servo.step(servo.start(), pulsed(1000), LOOP).rpm(), 1e-9);
        assertEquals(100, servo.step(servo.start(), pulsed(2600), LOOP).rpm(), 1e-9);
    }

    @Test
    public void aClockwiseServoTurnsTheOtherWay() {
        ContinuousServo servo = servo(TurnDirection.CLOCKWISE, ContinuousServoValue.FULL_SPEED, 100);

        assertEquals(-90, servo.step(servo.start(), pulsed(2400), LOOP).rpm(), 1e-9);
    }

    @Test
    public void withNoPulseItStandsStillWhereItIs() {
        ContinuousServo servo = servo(TurnDirection.COUNTERCLOCKWISE);
        ContinuousServo.State turned = servo.step(servo.start(), pulsed(2500), LOOP);

        ContinuousServo.State stopped = servo.step(turned, ServoSignal.none(), LOOP);

        assertEquals(0, stopped.rpm(), 0);
        assertEquals(0, stopped.pulse(), 0);
        assertEquals(turned.degrees(), stopped.degrees(), 0);
    }
}
