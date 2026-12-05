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

    public record Reading(
            MechanismName name,
            DeviceName motor,
            double degrees,
            double degreesPerSecond,
            double power,
            double amps,
            ArmStop stop) {}

    private record Turning(
            Rig.ArmMechanism mechanism, Arm.State state, HubPort.State port, Power applied, double amps, ArmStop stop) {
        private Sense operational() {
            return HubPort.operational(mechanism.arm().motor().configuredAs().declared(), Sense.FORWARD);
        }

        private Count raw() {
            Count counted = mechanism.arm().count(state);
            Sense operational = operational();
            return new Count(operational.of(counted.ticks()), operational.of(counted.ticksPerSecond()));
        }

        private Asked askedOf(Map<DeviceName, Asked> asked) {
            Asked given = asked.get(mechanism.arm().motorName());
            if (given != null) {
                return given;
            }
            return new Asked(
                    new HubPort.Wrote(
                            mechanism.arm().motor().configuredAs(),
                            Sense.FORWARD,
                            RunMode.RUN_WITHOUT_ENCODER,
                            new Written.Powered(0)),
                    ZeroPower.UNKNOWN);
        }

        private Checked<Turning> step(Map<DeviceName, Asked> asked, Seconds dt) {
            Asked given = askedOf(asked);
            return HubPort.drive(given.wrote(), port, raw(), dt)
                    .fold(
                            driven -> {
                                Power turning = Power.clamped(
                                        operational().of(driven.power().value()));
                                MotorDrive drive = MotorDrive.of(turning, given.zeroPower(), BATTERY_VOLTS);
                                Arm.Stepped stepped = mechanism.arm().step(state, drive, dt);
                                return Checked.ok(new Turning(
                                        mechanism,
                                        stepped.state(),
                                        driven.next(),
                                        turning,
                                        stepped.amps(),
                                        stepped.stop()));
                            },
                            rule -> Checked.rejected(mechanism.name().name() + ": " + rule));
        }

        private Reading reading() {
            return new Reading(
                    mechanism.name(),
                    mechanism.arm().motorName(),
                    state.degrees(),
                    StrictMath.toDegrees(state.radiansPerSecond()),
                    applied.value(),
                    amps,
                    stop);
        }
    }

    private final List<Turning> turning;

    private RigWorld(List<Turning> turning) {
        this.turning = turning;
    }

    public static RigWorld of(Rig rig) {
        List<Turning> turning = new ArrayList<>();
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (mechanism instanceof Rig.ArmMechanism arm) {
                Arm.State start = arm.arm().start();
                turning.add(new Turning(
                        arm,
                        start,
                        HubPort.State.fresh(),
                        Power.none(),
                        0,
                        arm.arm().stopAt(start)));
            }
        }
        return new RigWorld(List.copyOf(turning));
    }

    public Checked<RigWorld> step(Map<DeviceName, Asked> asked, Seconds dt) {
        int steps = (int) StrictMath.max(
                1, StrictMath.min(MOST_PORT_STEPS, StrictMath.ceil(dt.value() / LONGEST_PORT_STEP_SECONDS)));
        Seconds each = dt.dividedInto(steps);
        Checked<List<Turning>> now = Checked.ok(turning);
        for (int step = 0; step < steps; step++) {
            now = now.then(before -> stepped(before, asked, each));
        }
        return now.map(RigWorld::new);
    }

    private static Checked<List<Turning>> stepped(List<Turning> before, Map<DeviceName, Asked> asked, Seconds dt) {
        Checked<List<Turning>> after = Checked.ok(List.of());
        for (Turning one : before) {
            after = after.then(done -> one.step(asked, dt).map(next -> appended(done, next)));
        }
        return after;
    }

    private static List<Turning> appended(List<Turning> before, Turning one) {
        List<Turning> after = new ArrayList<>(before);
        after.add(one);
        return after;
    }

    public Map<DeviceName, Encoder> reports(Map<DeviceName, Asked> asked) {
        Map<DeviceName, Encoder> reports = new HashMap<>();
        for (Turning one : turning) {
            reports.put(
                    one.mechanism().arm().motorName(),
                    HubPort.reports(one.askedOf(asked).wrote(), one.port(), one.raw()));
        }
        return reports;
    }

    public List<Reading> readings() {
        List<Reading> readings = new ArrayList<>();
        for (Turning one : turning) {
            readings.add(one.reading());
        }
        return readings;
    }
}
