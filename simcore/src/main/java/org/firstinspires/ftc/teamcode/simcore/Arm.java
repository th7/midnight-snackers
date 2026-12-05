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
    private final ArmDirection direction;

    public record State(double radians, double radiansPerSecond) {
        public double degrees() {
            return StrictMath.toDegrees(radians);
        }
    }

    public record Stepped(State state, double amps, ArmStop stop) {}

    private Arm(RevMotor motor, EnumMap<ArmValue, Double> values, DeviceName motorName, ArmDirection direction) {
        this.motor = motor;
        this.values = values;
        this.motorName = motorName;
        this.direction = direction;
    }

    public static Checked<Arm> of(
            RevMotor motor, Map<ArmValue, Double> given, DeviceName motorName, ArmDirection direction) {
        EnumMap<ArmValue, Double> values = new EnumMap<>(ArmValue.class);
        for (ArmValue value : ArmValue.values()) {
            Double asked = given.get(value);
            Checked<Double> admitted = value.admits(asked == null ? value.byDefault() : asked);
            if (admitted instanceof Checked.Rejected<Double> rejected) {
                return Checked.rejected(rejected.rule());
            }
            values.put(value, admitted.orElse(value.byDefault()));
        }
        Arm arm = new Arm(motor, values, motorName, direction);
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

    public ArmDirection direction() {
        return direction;
    }

    public State start() {
        return new State(radiansOf(ArmValue.START), 0);
    }

    public ArmStop stopAt(State state) {
        if (state.radians() <= radiansOf(ArmValue.LOWER_STOP)) {
            return ArmStop.LOWER;
        }
        if (state.radians() >= radiansOf(ArmValue.UPPER_STOP)) {
            return ArmStop.UPPER;
        }
        return ArmStop.NONE;
    }

    public Stepped step(State state, MotorDrive drive, Seconds dt) {
        int substeps = (int)
                StrictMath.max(1, StrictMath.min(MOST_SUBSTEPS, StrictMath.ceil(dt.value() / LONGEST_SUBSTEP_SECONDS)));
        double h = dt.value() / substeps;
        State now = state;
        for (int substep = 0; substep < substeps; substep++) {
            now = substep(now, drive, h);
        }
        return new Stepped(now, amps(now, drive), stopAt(now));
    }

    public Count count(State state) {
        double turnsPerRadian = direction.sign() * value(ArmValue.GEAR_RATIO) * motor.countsPerTurn() / WHOLE_TURN;
        return new Count(
                (state.radians() - radiansOf(ArmValue.START)) * turnsPerRadian,
                state.radiansPerSecond() * turnsPerRadian);
    }

    private State substep(State state, MotorDrive drive, double h) {
        double mass = value(ArmValue.MASS);
        double reach = value(ArmValue.PIVOT_TO_MASS);
        double inertia = mass * reach * reach;
        double gravity = -mass * STANDARD_GRAVITY * reach * StrictMath.cos(state.radians());
        double gear = value(ArmValue.GEAR_RATIO);
        double pushed = gravity;
        double damping = 0;
        if (drive instanceof MotorDrive.Driven driven) {
            pushed += direction.sign() * gear * motor.torque(driven.volts(), 0);
            damping = gear * gear * motor.stallNewtonMetres() / motor.freeRadiansPerSecond();
        }
        double radians;
        double radiansPerSecond;
        if (damping > 0) {
            double rate = damping / inertia;
            double settled = pushed / damping;
            double left = StrictMath.exp(-rate * h);
            radiansPerSecond = settled + (state.radiansPerSecond() - settled) * left;
            radians = state.radians() + settled * h + (state.radiansPerSecond() - settled) * (1 - left) / rate;
        } else {
            double accelerating = pushed / inertia;
            radiansPerSecond = state.radiansPerSecond() + accelerating * h;
            radians = state.radians() + state.radiansPerSecond() * h + accelerating * h * h / 2;
        }
        double lower = radiansOf(ArmValue.LOWER_STOP);
        double upper = radiansOf(ArmValue.UPPER_STOP);
        if (radians >= upper) {
            return new State(upper, 0);
        }
        if (radians <= lower) {
            return new State(lower, 0);
        }
        return new State(radians, radiansPerSecond);
    }

    private double amps(State state, MotorDrive drive) {
        if (drive instanceof MotorDrive.Driven driven) {
            return motor.amps(driven.volts(), direction.sign() * value(ArmValue.GEAR_RATIO) * state.radiansPerSecond());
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
                && direction == that.direction;
    }

    @Override
    public int hashCode() {
        return values.hashCode() * 31 + motorName.hashCode();
    }

    @Override
    public String toString() {
        return "an arm on " + motor.label() + " named " + motorName + " " + values;
    }
}
