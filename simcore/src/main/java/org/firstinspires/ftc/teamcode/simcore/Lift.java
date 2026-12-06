package org.firstinspires.ftc.teamcode.simcore;

import java.util.EnumMap;
import java.util.Map;

public final class Lift {
    public static final double LONGEST_SUBSTEP_SECONDS = 0.001;
    private static final int MOST_SUBSTEPS = 10000;

    private final RevMotor motor;
    private final EnumMap<LiftValue, Double> values;
    private final DeviceName motorName;
    private final RaiseDirection direction;

    public record State(double metres, double metresPerSecond) {}

    public record Stepped(State state, double amps, HardStop stop) {}

    private Lift(RevMotor motor, EnumMap<LiftValue, Double> values, DeviceName motorName, RaiseDirection direction) {
        this.motor = motor;
        this.values = values;
        this.motorName = motorName;
        this.direction = direction;
    }

    public static Checked<Lift> of(
            RevMotor motor, Map<LiftValue, Double> given, DeviceName motorName, RaiseDirection direction) {
        return MechanismValue.admitted(LiftValue.values(), given, new EnumMap<>(LiftValue.class))
                .then(values -> checked(new Lift(motor, values, motorName, direction)));
    }

    private static Checked<Lift> checked(Lift lift) {
        double lower = lift.value(LiftValue.LOWER_STOP);
        double upper = lift.value(LiftValue.UPPER_STOP);
        double start = lift.value(LiftValue.START);
        if (!(lower < upper)) {
            return Checked.rejected("a lift's lower stop is below its upper stop, not at " + lower
                    + " m with the upper at " + upper + " m");
        }
        if (!(start >= lower && start <= upper)) {
            return Checked.rejected(
                    "a lift starts between its stops, " + lower + " to " + upper + " m, not at " + start + " m");
        }
        return Checked.ok(lift);
    }

    public RevMotor motor() {
        return motor;
    }

    public double value(LiftValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public DeviceName motorName() {
        return motorName;
    }

    public RaiseDirection direction() {
        return direction;
    }

    public State start() {
        return new State(value(LiftValue.START), 0);
    }

    public HardStop stopAt(State state) {
        return axis().stopAt(state.metres());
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
        double countsPerMetre =
                direction.sign() * value(LiftValue.GEAR_RATIO) * motor.countsPerTurn() / circumference();
        return new Count(
                (state.metres() - value(LiftValue.START)) * countsPerMetre, state.metresPerSecond() * countsPerMetre);
    }

    private State substep(State state, MotorDrive drive, double h, Stray stray) {
        double mass = value(LiftValue.MASS) * stray.mass();
        double pushed = -mass * Arm.STANDARD_GRAVITY;
        double damping = 0;
        if (drive instanceof MotorDrive.Driven driven) {
            double gearOverRadius = value(LiftValue.GEAR_RATIO) / radius();
            pushed += direction.sign() * gearOverRadius * stray.torque(motor, driven.volts(), 0);
            damping = gearOverRadius * gearOverRadius * stray.damping(motor);
        }
        Axis.At moved = axis(mass).moved(new Axis.At(state.metres(), state.metresPerSecond()), pushed, damping, h);
        return new State(moved.place(), moved.rate());
    }

    private Axis axis() {
        return axis(value(LiftValue.MASS));
    }

    private Axis axis(double mass) {
        return new Axis(mass, value(LiftValue.LOWER_STOP), value(LiftValue.UPPER_STOP));
    }

    private double amps(State state, MotorDrive drive, Stray stray) {
        if (drive instanceof MotorDrive.Driven driven) {
            return stray.amps(
                    motor,
                    driven.volts(),
                    direction.sign() * value(LiftValue.GEAR_RATIO) * state.metresPerSecond() / radius());
        }
        return 0;
    }

    private double radius() {
        return value(LiftValue.SPOOL_DIAMETER) / 2;
    }

    private double circumference() {
        return StrictMath.PI * value(LiftValue.SPOOL_DIAMETER);
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Lift that
                && motor == that.motor
                && values.equals(that.values)
                && motorName.equals(that.motorName)
                && direction == that.direction;
    }

    @Override
    public int hashCode() {
        return values.hashCode() * 31 + motorName.hashCode();
    }

    @Override
    public String toString() {
        return "a lift on " + motor.label() + " named " + motorName + " " + values;
    }
}
