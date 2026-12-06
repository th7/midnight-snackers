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
        EnumMap<LiftValue, Double> values = new EnumMap<>(LiftValue.class);
        for (LiftValue value : LiftValue.values()) {
            Double asked = given.get(value);
            Checked<Double> admitted = value.admits(asked == null ? value.byDefault() : asked);
            if (admitted instanceof Checked.Rejected<Double> rejected) {
                return Checked.rejected(rejected.rule());
            }
            values.put(value, admitted.orElse(value.byDefault()));
        }
        Lift lift = new Lift(motor, values, motorName, direction);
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
        int substeps = Axis.substeps(dt, LONGEST_SUBSTEP_SECONDS, MOST_SUBSTEPS);
        double h = dt.value() / substeps;
        State now = state;
        for (int substep = 0; substep < substeps; substep++) {
            now = substep(now, drive, h);
        }
        return new Stepped(now, amps(now, drive), stopAt(now));
    }

    public Count count(State state) {
        double countsPerMetre =
                direction.sign() * value(LiftValue.GEAR_RATIO) * motor.countsPerTurn() / circumference();
        return new Count(
                (state.metres() - value(LiftValue.START)) * countsPerMetre, state.metresPerSecond() * countsPerMetre);
    }

    private State substep(State state, MotorDrive drive, double h) {
        double pushed = -value(LiftValue.MASS) * Arm.STANDARD_GRAVITY;
        double damping = 0;
        if (drive instanceof MotorDrive.Driven driven) {
            double gearOverRadius = value(LiftValue.GEAR_RATIO) / radius();
            pushed += direction.sign() * gearOverRadius * motor.torque(driven.volts(), 0);
            damping = gearOverRadius * gearOverRadius * motor.stallNewtonMetres() / motor.freeRadiansPerSecond();
        }
        Axis.At moved = axis().moved(new Axis.At(state.metres(), state.metresPerSecond()), pushed, damping, h);
        return new State(moved.place(), moved.rate());
    }

    private Axis axis() {
        return new Axis(value(LiftValue.MASS), value(LiftValue.LOWER_STOP), value(LiftValue.UPPER_STOP));
    }

    private double amps(State state, MotorDrive drive) {
        if (drive instanceof MotorDrive.Driven driven) {
            return motor.amps(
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
