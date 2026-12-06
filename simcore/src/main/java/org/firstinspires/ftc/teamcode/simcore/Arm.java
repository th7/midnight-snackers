package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public final class Arm {
    public static final double STANDARD_GRAVITY = 9.80665;
    public static final double LONGEST_SUBSTEP_SECONDS = 0.001;
    private static final int MOST_SUBSTEPS = 10000;
    private static final double WHOLE_TURN = 2 * StrictMath.PI;

    private final RevMotor motor;
    private final EnumMap<ArmValue, Double> values;
    private final DeviceName motorName;
    private final RaiseDirection direction;
    private final RunsOn runsOn;

    public record State(double radians, double radiansPerSecond) {
        public double degrees() {
            return StrictMath.toDegrees(radians);
        }
    }

    public record Stepped(State state, double amps, HardStop stop) {}

    private Arm(
            RevMotor motor,
            EnumMap<ArmValue, Double> values,
            DeviceName motorName,
            RaiseDirection direction,
            RunsOn runsOn) {
        this.motor = motor;
        this.values = values;
        this.motorName = motorName;
        this.direction = direction;
        this.runsOn = runsOn;
    }

    public static Checked<Arm> of(
            RevMotor motor, Map<ArmValue, Double> given, DeviceName motorName, RaiseDirection direction) {
        return MechanismValue.admitted(ArmValue.values(), given, new EnumMap<>(ArmValue.class))
                .then(values -> checked(new Arm(motor, values, motorName, direction, RunsOn.physical())));
    }

    private static Checked<Arm> checked(Arm arm) {
        double lower = arm.value(ArmValue.LOWER_STOP);
        double upper = arm.value(ArmValue.UPPER_STOP);
        double start = arm.value(ArmValue.START);
        if (!(lower < upper)) {
            return Checked.rejected("an arm's lower stop is below its upper stop, not at " + lower
                    + " deg with the upper at " + upper + " deg");
        }
        if (!(start >= lower && start <= upper)) {
            return Checked.rejected(
                    "an arm starts between its stops, " + lower + " to " + upper + " deg, not at " + start + " deg");
        }
        return Checked.ok(arm);
    }

    public RevMotor motor() {
        return motor;
    }

    public double value(ArmValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public DeviceName motorName() {
        return motorName;
    }

    public RaiseDirection direction() {
        return direction;
    }

    public RunsOn runsOn() {
        return runsOn;
    }

    public Arm runningOn(RunsOn changed) {
        return new Arm(motor, values, motorName, direction, changed);
    }

    public State start() {
        return new State(radiansOf(ArmValue.START), 0);
    }

    public HardStop stopAt(State state) {
        return axis().stopAt(state.radians());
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
        return new Stepped(now, amps(now, drive, stray), stopAt(now));
    }

    public Count count(State state) {
        double turnsPerRadian = ticksPerRadian();
        return new Count(
                (state.radians() - radiansOf(ArmValue.START)) * turnsPerRadian,
                state.radiansPerSecond() * turnsPerRadian);
    }

    private double ticksPerRadian() {
        return direction.sign() * value(ArmValue.GEAR_RATIO) * motor.countsPerTurn() / WHOLE_TURN;
    }

    private State substep(State state, MotorDrive drive, double h, Stray stray) {
        if (runsOn instanceof RunsOn.Fitted fitted) {
            double falling = -STANDARD_GRAVITY * StrictMath.cos(state.radians()) / value(ArmValue.PIVOT_TO_MASS);
            Axis.At moved = Fitting.of(fitted.feedforward(), stray)
                    .moved(
                            axis(),
                            new Axis.At(state.radians(), state.radiansPerSecond()),
                            ticksPerRadian(),
                            falling,
                            drive,
                            h);
            return new State(moved.place(), moved.rate());
        }
        double mass = value(ArmValue.MASS) * stray.mass();
        double reach = value(ArmValue.PIVOT_TO_MASS);
        double pushed = -mass * STANDARD_GRAVITY * reach * StrictMath.cos(state.radians());
        double gear = value(ArmValue.GEAR_RATIO);
        double damping = 0;
        if (drive instanceof MotorDrive.Driven driven) {
            pushed += direction.sign() * gear * stray.torque(motor, driven.volts(), 0);
            damping = gear * gear * stray.damping(motor);
        }
        Axis.At moved = axis(mass).moved(new Axis.At(state.radians(), state.radiansPerSecond()), pushed, damping, h);
        return new State(moved.place(), moved.rate());
    }

    private Axis axis() {
        return axis(value(ArmValue.MASS));
    }

    private Axis axis(double mass) {
        double reach = value(ArmValue.PIVOT_TO_MASS);
        return new Axis(mass * reach * reach, radiansOf(ArmValue.LOWER_STOP), radiansOf(ArmValue.UPPER_STOP));
    }

    private double amps(State state, MotorDrive drive, Stray stray) {
        if (runsOn instanceof RunsOn.Fitted fitted) {
            return Fitting.of(fitted.feedforward(), stray)
                    .amps(motor, drive, state.radiansPerSecond() * ticksPerRadian(), stray);
        }
        if (drive instanceof MotorDrive.Driven driven) {
            return stray.amps(
                    motor, driven.volts(), direction.sign() * value(ArmValue.GEAR_RATIO) * state.radiansPerSecond());
        }
        return 0;
    }

    private double radiansOf(ArmValue angle) {
        return StrictMath.toRadians(value(angle));
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Arm that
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
        return "an arm on " + motor.label() + " named " + motorName + " " + values + " on " + runsOn;
    }
}
