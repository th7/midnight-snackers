package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public final class RigWorld {
    public static final double BATTERY_VOLTS = 12;
    public static final double LONGEST_PORT_STEP_SECONDS = 0.005;
    private static final int MOST_PORT_STEPS = 10000;

    public record Asked(HubPort.Wrote wrote, ZeroPower zeroPower) {}

    public record Reported(Encoder encoder, boolean busy) {}

    public record ArmReading(
            MechanismName name,
            DeviceName motor,
            double degrees,
            double degreesPerSecond,
            double power,
            double amps,
            HardStop stop,
            boolean busy) {}

    public record LiftReading(
            MechanismName name,
            DeviceName motor,
            double metres,
            double metresPerSecond,
            double power,
            double amps,
            HardStop stop,
            boolean busy) {}

    public record SwitchReading(DeviceName name, MechanismName mechanism, HardStop at, boolean pressed) {}

    public record Readings(List<ArmReading> arms, List<LiftReading> lifts, List<SwitchReading> switches) {
        public Readings {
            arms = List.copyOf(arms);
            lifts = List.copyOf(lifts);
            switches = List.copyOf(switches);
        }
    }

    private sealed interface Body permits ArmBody, LiftBody {
        Rig.Motor motor();

        Count count();

        Moved step(MotorDrive drive, Seconds dt);
    }

    private record Moved(Body body, double amps, HardStop stop) {}

    private record ArmBody(Arm arm, Arm.State state) implements Body {
        @Override
        public Rig.Motor motor() {
            return new Rig.Motor(arm.motorName(), arm.motor());
        }

        @Override
        public Count count() {
            return arm.count(state);
        }

        @Override
        public Moved step(MotorDrive drive, Seconds dt) {
            Arm.Stepped stepped = arm.step(state, drive, dt);
            return new Moved(new ArmBody(arm, stepped.state()), stepped.amps(), stepped.stop());
        }
    }

    private record LiftBody(Lift lift, Lift.State state) implements Body {
        @Override
        public Rig.Motor motor() {
            return new Rig.Motor(lift.motorName(), lift.motor());
        }

        @Override
        public Count count() {
            return lift.count(state);
        }

        @Override
        public Moved step(MotorDrive drive, Seconds dt) {
            Lift.Stepped stepped = lift.step(state, drive, dt);
            return new Moved(new LiftBody(lift, stepped.state()), stepped.amps(), stepped.stop());
        }
    }

    private record Moving(
            Rig.Mechanism mechanism,
            Body body,
            HubPort.State port,
            Power applied,
            double amps,
            HardStop stop,
            boolean busy) {
        private Sense operational() {
            return HubPort.operational(body.motor().motor().configuredAs().declared(), Sense.FORWARD);
        }

        private Count raw() {
            Count counted = body.count();
            Sense operational = operational();
            return new Count(operational.of(counted.ticks()), operational.of(counted.ticksPerSecond()));
        }

        private Asked askedOf(Map<DeviceName, Asked> asked) {
            Asked given = asked.get(body.motor().name());
            if (given != null) {
                return given;
            }
            return new Asked(
                    new HubPort.Wrote(
                            body.motor().motor().configuredAs(),
                            Sense.FORWARD,
                            RunMode.RUN_WITHOUT_ENCODER,
                            new Written.Powered(0),
                            new HubPort.Target(0, TargetTolerance.sdkDefault())),
                    ZeroPower.UNKNOWN);
        }

        private Checked<Moving> step(Map<DeviceName, Asked> asked, Seconds dt) {
            Asked given = askedOf(asked);
            return HubPort.drive(given.wrote(), HubPort.PositionLoop.CLOSED, port, raw(), dt)
                    .fold(
                            driven -> {
                                Power turning = Power.clamped(
                                        operational().of(driven.power().value()));
                                MotorDrive drive = MotorDrive.of(turning, given.zeroPower(), BATTERY_VOLTS);
                                Moved moved = body.step(drive, dt);
                                Moving next = new Moving(
                                        mechanism,
                                        moved.body(),
                                        driven.next(),
                                        turning,
                                        moved.amps(),
                                        moved.stop(),
                                        false);
                                return Checked.ok(next.busyAs(given.wrote()));
                            },
                            rule -> Checked.rejected(mechanism.name().name() + ": " + rule));
        }

        private Moving busyAs(HubPort.Wrote wrote) {
            return new Moving(mechanism, body, port, applied, amps, stop, HubPort.busy(wrote, port, raw()));
        }
    }

    private final List<Moving> moving;

    private RigWorld(List<Moving> moving) {
        this.moving = moving;
    }

    public static RigWorld of(Rig rig) {
        List<Moving> moving = new ArrayList<>();
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (mechanism instanceof Rig.ArmMechanism arm) {
                Arm.State start = arm.arm().start();
                moving.add(new Moving(
                        arm,
                        new ArmBody(arm.arm(), start),
                        HubPort.State.fresh(),
                        Power.none(),
                        0,
                        arm.arm().stopAt(start),
                        false));
            } else if (mechanism instanceof Rig.LiftMechanism lift) {
                Lift.State start = lift.lift().start();
                moving.add(new Moving(
                        lift,
                        new LiftBody(lift.lift(), start),
                        HubPort.State.fresh(),
                        Power.none(),
                        0,
                        lift.lift().stopAt(start),
                        false));
            }
        }
        return new RigWorld(List.copyOf(moving));
    }

    public Checked<RigWorld> step(Map<DeviceName, Asked> asked, Seconds dt) {
        int steps = Axis.substeps(dt, LONGEST_PORT_STEP_SECONDS, MOST_PORT_STEPS);
        Seconds each = dt.dividedInto(steps);
        Checked<List<Moving>> now = Checked.ok(moving);
        for (int step = 0; step < steps; step++) {
            now = now.then(before -> stepped(before, asked, each));
        }
        return now.map(RigWorld::new);
    }

    private static Checked<List<Moving>> stepped(List<Moving> before, Map<DeviceName, Asked> asked, Seconds dt) {
        Checked<List<Moving>> after = Checked.ok(List.of());
        for (Moving one : before) {
            after = after.then(done -> one.step(asked, dt).map(next -> appended(done, next)));
        }
        return after;
    }

    private static List<Moving> appended(List<Moving> before, Moving one) {
        List<Moving> after = new ArrayList<>(before);
        after.add(one);
        return after;
    }

    public Map<DeviceName, Reported> reports(Map<DeviceName, Asked> asked) {
        Map<DeviceName, Reported> reports = new HashMap<>();
        for (Moving one : moving) {
            HubPort.Wrote wrote = one.askedOf(asked).wrote();
            reports.put(
                    one.body().motor().name(),
                    new Reported(
                            HubPort.reports(wrote, one.port(), one.raw()), HubPort.busy(wrote, one.port(), one.raw())));
        }
        return reports;
    }

    public Readings readings() {
        return new Readings(arms(), lifts(), switches());
    }

    public List<ArmReading> arms() {
        List<ArmReading> readings = new ArrayList<>();
        for (Moving one : moving) {
            if (one.body() instanceof ArmBody arm) {
                readings.add(new ArmReading(
                        one.mechanism().name(),
                        arm.arm().motorName(),
                        arm.state().degrees(),
                        StrictMath.toDegrees(arm.state().radiansPerSecond()),
                        one.applied().value(),
                        one.amps(),
                        one.stop(),
                        one.busy()));
            }
        }
        return readings;
    }

    public List<LiftReading> lifts() {
        List<LiftReading> readings = new ArrayList<>();
        for (Moving one : moving) {
            if (one.body() instanceof LiftBody lift) {
                readings.add(new LiftReading(
                        one.mechanism().name(),
                        lift.lift().motorName(),
                        lift.state().metres(),
                        lift.state().metresPerSecond(),
                        one.applied().value(),
                        one.amps(),
                        one.stop(),
                        one.busy()));
            }
        }
        return readings;
    }

    public List<SwitchReading> switches() {
        List<SwitchReading> readings = new ArrayList<>();
        for (Moving one : moving) {
            for (LimitSwitches.Switch each : one.mechanism().switches().each()) {
                readings.add(
                        new SwitchReading(each.name(), one.mechanism().name(), each.at(), each.pressedAt(one.stop())));
            }
        }
        return readings;
    }
}
