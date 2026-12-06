package org.firstinspires.ftc.teamcode.simcore;

public final class HubPort {
    public static final double MOST_TICKS_PER_SECOND = 32767;
    public static final double POSITION_P_TICKS_PER_SECOND_PER_TICK = 10;

    private HubPort() {}

    public enum PositionLoop {
        REFUSED,
        CLOSED
    }

    public record Target(int ticks, TargetTolerance tolerance) {}

    public record Wrote(MotorType type, Sense direction, RunMode mode, Written written, Target target) {}

    public record State(VelocityLoop loop, double zeroTicks) {
        public static State fresh() {
            return new State(VelocityLoop.idle(), 0);
        }
    }

    public record Driven(Power power, State next) {}

    public static Sense operational(Turning declared, Sense direction) {
        if (declared == Turning.CLOCKWISE) {
            return direction;
        }
        return direction == Sense.FORWARD ? Sense.REVERSE : Sense.FORWARD;
    }

    public static Checked<Driven> drive(
            Wrote wrote, PositionLoop positionLoop, State state, Count measured, Seconds dt) {
        Sense operational = operational(wrote.type().declared(), wrote.direction());
        double achievable = wrote.type().achievableTicksPerSecond();
        return switch (wrote.mode()) {
            case RUN_WITHOUT_ENCODER ->
                Checked.ok(new Driven(
                        Power.clamped(operational.of(openLoopPower(wrote.written(), achievable))),
                        new State(VelocityLoop.idle(), state.zeroTicks())));
            case RUN_USING_ENCODER -> {
                VelocityLoop.Stepped stepped = state.loop()
                        .toward(operational.of(targetTicksPerSecond(wrote.written(), achievable)), measured, dt);
                yield Checked.ok(new Driven(stepped.power(), new State(stepped.loop(), state.zeroTicks())));
            }
            case STOP_AND_RESET_ENCODER ->
                Checked.ok(new Driven(Power.none(), new State(VelocityLoop.idle(), measured.ticks())));
            case RUN_TO_POSITION -> {
                if (positionLoop == PositionLoop.REFUSED) {
                    yield Checked.rejected("the simulator does not run a motor in RUN_TO_POSITION yet: drive it with"
                            + " RUN_WITHOUT_ENCODER or RUN_USING_ENCODER, or ask for RUN_TO_POSITION in an issue");
                }
                double most = StrictMath.abs(targetTicksPerSecond(wrote.written(), achievable));
                double toward =
                        POSITION_P_TICKS_PER_SECOND_PER_TICK * operational.of(ticksToGo(wrote, state, measured));
                VelocityLoop.Stepped stepped =
                        state.loop().toward(StrictMath.max(-most, StrictMath.min(most, toward)), measured, dt);
                yield Checked.ok(new Driven(stepped.power(), new State(stepped.loop(), state.zeroTicks())));
            }
        };
    }

    public static boolean busy(Wrote wrote, State state, Count raw) {
        return wrote.mode() == RunMode.RUN_TO_POSITION
                && StrictMath.abs(ticksToGo(wrote, state, raw))
                        > wrote.target().tolerance().ticks();
    }

    private static double ticksToGo(Wrote wrote, State state, Count raw) {
        return (double) wrote.target().ticks() - reports(wrote, state, raw).position();
    }

    public static Encoder reports(Wrote wrote, State state, Count raw) {
        Sense operational = operational(wrote.type().declared(), wrote.direction());
        return Encoder.asTheHubReports(
                operational.of(raw.ticks() - state.zeroTicks()), operational.of(raw.ticksPerSecond()));
    }

    private static double openLoopPower(Written written, double achievable) {
        if (written instanceof Written.AtVelocity velocity) {
            return velocity.ticksPerSecond() / achievable;
        }
        return written instanceof Written.Powered powered ? powered.power() : 0;
    }

    private static double targetTicksPerSecond(Written written, double achievable) {
        if (written instanceof Written.AtVelocity velocity) {
            return StrictMath.max(
                    -MOST_TICKS_PER_SECOND,
                    StrictMath.min(MOST_TICKS_PER_SECOND, StrictMath.floor(velocity.ticksPerSecond() + 0.5)));
        }
        return written instanceof Written.Powered powered
                ? Power.clamped(powered.power()).value() * achievable
                : 0;
    }
}
