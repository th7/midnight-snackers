package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public final class PositionServo {
    private final EnumMap<PositionServoValue, Double> values;
    private final DeviceName servoName;
    private final TurnDirection direction;

    public record State(Ramp horn, double commandedDegrees, TurnDirection direction) {
        public double degrees() {
            return direction.sign() * horn.degrees();
        }
    }

    private PositionServo(EnumMap<PositionServoValue, Double> values, DeviceName servoName, TurnDirection direction) {
        this.values = values;
        this.servoName = servoName;
        this.direction = direction;
    }

    public static Checked<PositionServo> of(
            Map<PositionServoValue, Double> given, DeviceName servoName, TurnDirection direction) {
        return MechanismValue.admitted(PositionServoValue.values(), given, new EnumMap<>(PositionServoValue.class))
                .map(values -> new PositionServo(values, servoName, direction));
    }

    public double value(PositionServoValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public DeviceName servoName() {
        return servoName;
    }

    public TurnDirection direction() {
        return direction;
    }

    public State start() {
        double start = value(PositionServoValue.START);
        return new State(new Ramp(direction.sign() * start), start, direction);
    }

    public State step(State state, ServoSignal signal, Seconds dt) {
        Ramp horn = state.horn().slewedFromLevel(signal, value(PositionServoValue.SLEW), dt);
        double commanded = signal instanceof ServoSignal.Pulse
                ? direction.sign() * horn.askedFromLevel(signal)
                : state.commandedDegrees();
        return new State(horn, commanded, direction);
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof PositionServo that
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
        return "a servo named " + servoName + " " + values;
    }
}
