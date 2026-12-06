package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public final class ContinuousServo {
    private static final double DEGREES_PER_TURN = 360;
    private static final double SECONDS_PER_MINUTE = 60;

    private final EnumMap<ContinuousServoValue, Double> values;
    private final DeviceName servoName;
    private final TurnDirection direction;

    public record State(double degrees, double rpm, double pulse) {}

    private ContinuousServo(
            EnumMap<ContinuousServoValue, Double> values, DeviceName servoName, TurnDirection direction) {
        this.values = values;
        this.servoName = servoName;
        this.direction = direction;
    }

    public static Checked<ContinuousServo> of(
            Map<ContinuousServoValue, Double> given, DeviceName servoName, TurnDirection direction) {
        return MechanismValue.admitted(ContinuousServoValue.values(), given, new EnumMap<>(ContinuousServoValue.class))
                .map(values -> new ContinuousServo(values, servoName, direction));
    }

    public double value(ContinuousServoValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public DeviceName servoName() {
        return servoName;
    }

    public TurnDirection direction() {
        return direction;
    }

    public State start() {
        return new State(0, 0, 0);
    }

    public State step(State state, ServoSignal signal, Seconds dt) {
        Spinner.Turning turning = Spinner.turning(signal, direction == TurnDirection.COUNTERCLOCKWISE);
        double way =
                switch (turning.way()) {
                    case COUNTERCLOCKWISE -> 1;
                    case CLOCKWISE -> -1;
                    case STILL -> 0;
                };
        double rpm = way * turning.ofFull() * value(ContinuousServoValue.FULL_SPEED);
        double pulse = signal instanceof ServoSignal.Pulse heard ? heard.microseconds() : 0;
        return new State(
                Roller.withinATurn(state.degrees() + rpm * DEGREES_PER_TURN / SECONDS_PER_MINUTE * dt.value()),
                rpm,
                pulse);
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof ContinuousServo that
                && values.equals(that.values)
                && servoName.equals(that.servoName)
                && direction == that.direction;
    }

    @Override
    public int hashCode() {
        return values.hashCode() * 31 + servoName.hashCode();
    }

    @Override
    public String toString() {
        return "a continuous servo named " + servoName + " " + values;
    }
}
