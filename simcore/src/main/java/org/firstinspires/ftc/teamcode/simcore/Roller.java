package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public final class Roller {
    public static final double LONGEST_SUBSTEP_SECONDS = 0.001;
    private static final int MOST_SUBSTEPS = 10000;
    private static final double WHOLE_TURN = 2 * StrictMath.PI;
    private static final double DEGREES_PER_TURN = 360;
    private static final double SECONDS_PER_MINUTE = 60;

    private final RevMotor motor;
    private final EnumMap<RollerValue, Double> values;
    private final DeviceName motorName;
    private final TurnDirection direction;
    private final RunsOn runsOn;

    public record State(double radians, double radiansPerSecond) {
        public double degrees() {
            return withinATurn(StrictMath.toDegrees(radians));
        }

        public double rpm() {
            return radiansPerSecond / WHOLE_TURN * SECONDS_PER_MINUTE;
        }
    }

    public record Stepped(State state, double amps) {}

    private Roller(
            RevMotor motor,
            EnumMap<RollerValue, Double> values,
            DeviceName motorName,
            TurnDirection direction,
            RunsOn runsOn) {
        this.motor = motor;
        this.values = values;
        this.motorName = motorName;
        this.direction = direction;
        this.runsOn = runsOn;
    }

    public static Checked<Roller> of(
            RevMotor motor, Map<RollerValue, Double> given, DeviceName motorName, TurnDirection direction) {
        return MechanismValue.admitted(RollerValue.values(), given, new EnumMap<>(RollerValue.class))
                .map(values -> new Roller(motor, values, motorName, direction, RunsOn.physical()));
    }

    static double withinATurn(double degrees) {
        double within = StrictMath.IEEEremainder(degrees, DEGREES_PER_TURN);
        return within >= DEGREES_PER_TURN / 2 ? within - DEGREES_PER_TURN : within;
    }

    public RevMotor motor() {
        return motor;
    }

    public double value(RollerValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public DeviceName motorName() {
        return motorName;
    }

    public TurnDirection direction() {
        return direction;
    }

    public RunsOn runsOn() {
        return runsOn;
    }

    public Roller runningOn(RunsOn changed) {
        return new Roller(motor, values, motorName, direction, changed);
    }

    public State start() {
        return new State(0, 0);
    }

    public Stepped step(State state, MotorDrive drive, Seconds dt) {
        return step(state, drive, dt, Stray.none());
    }

    public Stepped step(State state, MotorDrive drive, Seconds dt, Stray stray) {
        int substeps = Axis.substeps(dt, LONGEST_SUBSTEP_SECONDS, MOST_SUBSTEPS);
        double h = dt.value() / substeps;
        State now = state;
        for (int substep = 0; substep < substeps; substep++) {
            now = substep(now, drive, h, stray);
        }
        return new Stepped(now, amps(now, drive, stray));
    }

    public Count count(State state) {
        double turnsPerRadian = ticksPerRadian();
        return new Count(state.radians() * turnsPerRadian, state.radiansPerSecond() * turnsPerRadian);
    }

    private double ticksPerRadian() {
        return direction.sign() * value(RollerValue.GEAR_RATIO) * motor.countsPerTurn() / WHOLE_TURN;
    }

    private State substep(State state, MotorDrive drive, double h, Stray stray) {
        if (runsOn instanceof RunsOn.Fitted fitted) {
            Axis.At moved = Fitting.of(fitted.feedforward(), stray)
                    .moved(
                            axis(stray),
                            new Axis.At(state.radians(), state.radiansPerSecond()),
                            ticksPerRadian(),
                            0,
                            drive,
                            h);
            return new State(moved.place(), moved.rate());
        }
        double gear = value(RollerValue.GEAR_RATIO);
        double pushed = 0;
        double damping = 0;
        if (drive instanceof MotorDrive.Driven driven) {
            pushed = direction.sign() * gear * stray.torque(motor, driven.volts(), 0);
            damping = gear * gear * stray.damping(motor);
        }
        Axis.At moved = axis(stray).moved(new Axis.At(state.radians(), state.radiansPerSecond()), pushed, damping, h);
        return new State(moved.place(), moved.rate());
    }

    private Axis axis(Stray stray) {
        double radius = value(RollerValue.RADIUS);
        return new Axis(
                value(RollerValue.MASS) * stray.mass() * radius * radius / 2,
                Double.NEGATIVE_INFINITY,
                Double.POSITIVE_INFINITY);
    }

    private double amps(State state, MotorDrive drive, Stray stray) {
        if (runsOn instanceof RunsOn.Fitted fitted) {
            return Fitting.of(fitted.feedforward(), stray)
                    .amps(motor, drive, state.radiansPerSecond() * ticksPerRadian(), stray);
        }
        if (drive instanceof MotorDrive.Driven driven) {
            return stray.amps(
                    motor, driven.volts(), direction.sign() * value(RollerValue.GEAR_RATIO) * state.radiansPerSecond());
        }
        return 0;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Roller that
                && motor == that.motor
                && values.equals(that.values)
                && motorName.equals(that.motorName)
                && direction == that.direction
                && runsOn.equals(that.runsOn);
    }

    @Override
    public int hashCode() {
        return values.hashCode() * 31 + motorName.hashCode();
    }

    @Override
    public String toString() {
        return "a roller on " + motor.label() + " named " + motorName + " " + values + " on " + runsOn;
    }
}
