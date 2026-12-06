package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

public final class RigWorld {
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

    public record RollerReading(
            MechanismName name,
            DeviceName motor,
            double degrees,
            double rpm,
            double power,
            double amps,
            boolean busy) {}

    public record ServoReading(MechanismName name, DeviceName servo, double commandedDegrees, double degrees) {}

    public record ContinuousServoReading(
            MechanismName name, DeviceName servo, double pulse, double rpm, double degrees) {}

    public record DriveMotorReading(DeviceName name, DriveSlot slot, double power, double amps, boolean busy) {}

    public record DrivetrainReading(
            MechanismName name,
            DriveLayout layout,
            double x,
            double y,
            double headingDegrees,
            double forward,
            double left,
            double degreesPerSecond,
            List<DriveMotorReading> motors) {
        public DrivetrainReading {
            motors = List.copyOf(motors);
        }

        public double headingRadians() {
            return StrictMath.toRadians(headingDegrees);
        }

        public double radiansPerSecond() {
            return StrictMath.toRadians(degreesPerSecond);
        }
    }

    public record Strayed(MechanismName name, Stray stray) {}

    public record Readings(
            List<ArmReading> arms,
            List<LiftReading> lifts,
            List<SwitchReading> switches,
            List<RollerReading> rollers,
            List<ServoReading> servos,
            List<ContinuousServoReading> continuousServos,
            List<DrivetrainReading> drivetrains,
            double volts,
            double loopSeconds) {
        public Readings {
            arms = List.copyOf(arms);
            lifts = List.copyOf(lifts);
            switches = List.copyOf(switches);
            rollers = List.copyOf(rollers);
            servos = List.copyOf(servos);
            continuousServos = List.copyOf(continuousServos);
            drivetrains = List.copyOf(drivetrains);
        }

        public Readings(
                List<ArmReading> arms,
                List<LiftReading> lifts,
                List<SwitchReading> switches,
                List<RollerReading> rollers,
                List<ServoReading> servos,
                List<ContinuousServoReading> continuousServos,
                double volts,
                double loopSeconds) {
            this(arms, lifts, switches, rollers, servos, continuousServos, List.of(), volts, loopSeconds);
        }

        public Readings(
                List<ArmReading> arms,
                List<LiftReading> lifts,
                List<SwitchReading> switches,
                List<RollerReading> rollers,
                List<ServoReading> servos,
                List<ContinuousServoReading> continuousServos) {
            this(
                    arms,
                    lifts,
                    switches,
                    rollers,
                    servos,
                    continuousServos,
                    RigCondition.FLATTEST_VOLTS.byDefault(),
                    RigCondition.LOOP_SECONDS.byDefault());
        }

        public Readings(List<DrivetrainReading> drivetrains) {
            this(
                    List.of(),
                    List.of(),
                    List.of(),
                    List.of(),
                    List.of(),
                    List.of(),
                    drivetrains,
                    RigCondition.FLATTEST_VOLTS.byDefault(),
                    RigCondition.LOOP_SECONDS.byDefault());
        }

        public Readings(List<ArmReading> arms, List<LiftReading> lifts, List<SwitchReading> switches) {
            this(arms, lifts, switches, List.of(), List.of(), List.of());
        }
    }

    private sealed interface Body permits ArmBody, LiftBody, RollerBody {
        Rig.Motor motor();

        Count count();

        Moved step(MotorDrive drive, Seconds dt, Stray stray);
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
        public Moved step(MotorDrive drive, Seconds dt, Stray stray) {
            Arm.Stepped stepped = arm.step(state, drive, dt, stray);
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
        public Moved step(MotorDrive drive, Seconds dt, Stray stray) {
            Lift.Stepped stepped = lift.step(state, drive, dt, stray);
            return new Moved(new LiftBody(lift, stepped.state()), stepped.amps(), stepped.stop());
        }
    }

    private record RollerBody(Roller roller, Roller.State state) implements Body {
        @Override
        public Rig.Motor motor() {
            return new Rig.Motor(roller.motorName(), roller.motor());
        }

        @Override
        public Count count() {
            return roller.count(state);
        }

        @Override
        public Moved step(MotorDrive drive, Seconds dt, Stray stray) {
            Roller.Stepped stepped = roller.step(state, drive, dt, stray);
            return new Moved(new RollerBody(roller, stepped.state()), stepped.amps(), HardStop.NONE);
        }
    }

    private sealed interface Servoed permits Positioned, Continuous {
        DeviceName servo();

        Servoed step(ServoSignal signal, Seconds dt);
    }

    private record Positioned(Rig.ServoMechanism mechanism, PositionServo.State state) implements Servoed {
        @Override
        public DeviceName servo() {
            return mechanism.servo().servoName();
        }

        @Override
        public Servoed step(ServoSignal signal, Seconds dt) {
            return new Positioned(mechanism, mechanism.servo().step(state, signal, dt));
        }
    }

    private record Continuous(Rig.ContinuousServoMechanism mechanism, ContinuousServo.State state) implements Servoed {
        @Override
        public DeviceName servo() {
            return mechanism.servo().servoName();
        }

        @Override
        public Servoed step(ServoSignal signal, Seconds dt) {
            return new Continuous(mechanism, mechanism.servo().step(state, signal, dt));
        }
    }

    private record Moving(
            Rig.Mechanism mechanism,
            Body body,
            Stray stray,
            HubPort.State port,
            Power applied,
            double amps,
            HardStop stop,
            boolean busy) {
        private double draw() {
            return applied.value() * amps;
        }

        private Sense operational() {
            return HubPort.operational(body.motor().motor().configuredAs().declared(), Sense.FORWARD);
        }

        private Count raw() {
            Count counted = body.count();
            Sense operational = operational();
            return new Count(operational.of(counted.ticks()), operational.of(counted.ticksPerSecond()));
        }

        private Asked askedOf(Map<DeviceName, Asked> asked) {
            return RigWorld.askedOf(asked, body.motor());
        }

        private Checked<Moving> step(Map<DeviceName, Asked> asked, Seconds dt, double volts) {
            Asked given = askedOf(asked);
            return HubPort.drive(given.wrote(), HubPort.PositionLoop.CLOSED, port, raw(), dt)
                    .fold(
                            driven -> {
                                Power turning = Power.clamped(
                                        operational().of(driven.power().value()));
                                MotorDrive drive = MotorDrive.of(turning, given.zeroPower(), volts);
                                Moved moved = body.step(drive, dt, stray);
                                Moving next = new Moving(
                                        mechanism,
                                        moved.body(),
                                        stray,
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
            return new Moving(mechanism, body, stray, port, applied, amps, stop, HubPort.busy(wrote, port, raw()));
        }
    }

    private record Driving(
            Rig.DrivetrainMechanism mechanism,
            RigDrivetrain.State state,
            Stray stray,
            Map<DeviceName, HubPort.State> ports,
            Map<DeviceName, Power> applied,
            Map<DeviceName, Double> amps,
            Map<DeviceName, Boolean> busy) {
        private RigDrivetrain drivetrain() {
            return mechanism.drivetrain();
        }

        private double draw() {
            double draw = 0;
            for (DriveMotor one : drivetrain().motors()) {
                draw += applied.getOrDefault(one.name(), Power.none()).value() * amps.getOrDefault(one.name(), 0.0);
            }
            return draw;
        }

        private Sense operational() {
            return HubPort.operational(drivetrain().motor().configuredAs().declared(), Sense.FORWARD);
        }

        private Count raw(DeviceName port) {
            Count counted = drivetrain().count(state, port);
            Sense operational = operational();
            return new Count(operational.of(counted.ticks()), operational.of(counted.ticksPerSecond()));
        }

        private HubPort.State port(DeviceName name) {
            return ports.getOrDefault(name, HubPort.State.fresh());
        }

        private Rig.Motor motor(DriveMotor one) {
            return new Rig.Motor(one.name(), drivetrain().motor());
        }

        private Checked<Driving> step(Map<DeviceName, Asked> asked, Seconds dt, double volts) {
            Map<DeviceName, MotorDrive> drives = new HashMap<>();
            Map<DeviceName, HubPort.State> nextPorts = new HashMap<>();
            Map<DeviceName, Power> nextApplied = new HashMap<>();
            Checked<Boolean> driven = Checked.ok(true);
            for (DriveMotor one : drivetrain().motors()) {
                Asked given = askedOf(asked, motor(one));
                driven = driven.then(ok -> HubPort.drive(
                                given.wrote(), HubPort.PositionLoop.CLOSED, port(one.name()), raw(one.name()), dt)
                        .fold(
                                done -> {
                                    Power turning = Power.clamped(
                                            operational().of(done.power().value()));
                                    drives.put(one.name(), MotorDrive.of(turning, given.zeroPower(), volts));
                                    nextPorts.put(one.name(), done.next());
                                    nextApplied.put(one.name(), turning);
                                    return Checked.ok(true);
                                },
                                rule -> Checked.rejected(mechanism.name().name() + ": " + rule)));
            }
            return driven.map(ok -> {
                RigDrivetrain.Stepped stepped = drivetrain().step(state, drives, dt, stray);
                Driving next = new Driving(
                        mechanism, stepped.state(), stray, nextPorts, nextApplied, stepped.amps(), new HashMap<>());
                Map<DeviceName, Boolean> nextBusy = new HashMap<>();
                for (DriveMotor one : drivetrain().motors()) {
                    nextBusy.put(
                            one.name(),
                            HubPort.busy(
                                    askedOf(asked, motor(one)).wrote(), next.port(one.name()), next.raw(one.name())));
                }
                return new Driving(mechanism, stepped.state(), stray, nextPorts, nextApplied, stepped.amps(), nextBusy);
            });
        }
    }

    private record Battery(double freshVolts, double ohms, double drainVoltsPerSecond, double seconds, double draw) {
        private double volts() {
            return freshVolts - drainVoltsPerSecond * seconds - ohms * draw;
        }

        private Battery after(Seconds dt, double drawn) {
            return new Battery(freshVolts, ohms, drainVoltsPerSecond, seconds + dt.value(), drawn);
        }
    }

    private final List<Moving> moving;
    private final List<Driving> driving;
    private final List<Servoed> servoed;
    private final List<Strayed> strays;
    private final Battery battery;
    private final Noise.Loop loop;
    private final Drawn<Seconds> coming;

    private RigWorld(
            List<Moving> moving,
            List<Driving> driving,
            List<Servoed> servoed,
            List<Strayed> strays,
            Battery battery,
            Noise.Loop loop,
            Drawn<Seconds> coming) {
        this.moving = moving;
        this.driving = driving;
        this.servoed = servoed;
        this.strays = strays;
        this.battery = battery;
        this.loop = loop;
        this.coming = coming;
    }

    private static Asked askedOf(Map<DeviceName, Asked> asked, Rig.Motor motor) {
        Asked given = asked.get(motor.name());
        if (given != null) {
            return given;
        }
        return new Asked(
                new HubPort.Wrote(
                        motor.motor().configuredAs(),
                        Sense.FORWARD,
                        RunMode.RUN_WITHOUT_ENCODER,
                        new Written.Powered(0),
                        new HubPort.Target(0, TargetTolerance.sdkDefault())),
                ZeroPower.UNKNOWN);
    }

    public static RigWorld of(Rig rig) {
        RigConditions conditions = rig.conditions();
        Noise.Loop steady = conditions.steadyLoop();
        return made(
                rig,
                new ArrayDeque<>(),
                conditions.value(RigCondition.FLATTEST_VOLTS),
                steady,
                steady.next(Draws.seeded(0)));
    }

    public static RigWorld seeded(Rig rig, long seed) {
        RigConditions conditions = rig.conditions();
        double spread = conditions.value(RigCondition.SPREAD);
        Draws draws = Draws.seeded(seed);
        Deque<Stray> strays = new ArrayDeque<>();
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (!mechanism.motors().isEmpty()) {
                Drawn<Stray> stray = Stray.drawn(draws, spread);
                strays.add(stray.value());
                draws = stray.next();
            }
        }
        Drawn<Double> fresh = Noise.between(
                draws, conditions.value(RigCondition.FLATTEST_VOLTS), conditions.value(RigCondition.FRESHEST_VOLTS));
        Noise.Loop varied = conditions.variedLoop();
        return made(rig, strays, fresh.value(), varied, varied.next(Draws.seeded(seed)));
    }

    private static RigWorld made(
            Rig rig, Deque<Stray> strays, double freshVolts, Noise.Loop loop, Drawn<Seconds> coming) {
        List<Moving> moving = new ArrayList<>();
        List<Driving> driving = new ArrayList<>();
        List<Servoed> servoed = new ArrayList<>();
        List<Strayed> strayed = new ArrayList<>();
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            Stray stray = mechanism.motors().isEmpty()
                    ? Stray.none()
                    : Optional.ofNullable(strays.poll()).orElse(Stray.none());
            if (!mechanism.motors().isEmpty()) {
                strayed.add(new Strayed(mechanism.name(), stray));
            }
            if (mechanism instanceof Rig.ArmMechanism arm) {
                Arm.State start = arm.arm().start();
                moving.add(new Moving(
                        arm,
                        new ArmBody(arm.arm(), start),
                        stray,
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
                        stray,
                        HubPort.State.fresh(),
                        Power.none(),
                        0,
                        lift.lift().stopAt(start),
                        false));
            } else if (mechanism instanceof Rig.RollerMechanism roller) {
                moving.add(new Moving(
                        roller,
                        new RollerBody(roller.roller(), roller.roller().start()),
                        stray,
                        HubPort.State.fresh(),
                        Power.none(),
                        0,
                        HardStop.NONE,
                        false));
            } else if (mechanism instanceof Rig.DrivetrainMechanism drivetrain) {
                driving.add(new Driving(
                        drivetrain,
                        drivetrain.drivetrain().start(),
                        stray,
                        new HashMap<>(),
                        new HashMap<>(),
                        new HashMap<>(),
                        new HashMap<>()));
            } else if (mechanism instanceof Rig.ServoMechanism servo) {
                servoed.add(new Positioned(servo, servo.servo().start()));
            } else if (mechanism instanceof Rig.ContinuousServoMechanism servo) {
                servoed.add(new Continuous(servo, servo.servo().start()));
            }
        }
        RigConditions conditions = rig.conditions();
        Battery battery = new Battery(
                freshVolts,
                conditions.value(RigCondition.RESISTANCE_OHMS),
                conditions.value(RigCondition.DRAIN_VOLTS_PER_SECOND),
                0,
                0);
        return new RigWorld(
                List.copyOf(moving),
                List.copyOf(driving),
                List.copyOf(servoed),
                List.copyOf(strayed),
                battery,
                loop,
                coming);
    }

    public double volts() {
        return battery.volts();
    }

    public Seconds loop() {
        return coming.value();
    }

    public List<Strayed> strays() {
        return strays;
    }

    public Checked<RigWorld> step(Map<DeviceName, Asked> asked, Seconds dt) {
        return step(asked, new HashMap<>(), dt);
    }

    private record Powered(List<Moving> moving, List<Driving> driving, Battery battery) {}

    public Checked<RigWorld> step(Map<DeviceName, Asked> asked, Map<DeviceName, ServoSignal> heard, Seconds dt) {
        int steps = Axis.substeps(dt, LONGEST_PORT_STEP_SECONDS, MOST_PORT_STEPS);
        Seconds each = dt.dividedInto(steps);
        Checked<Powered> now = Checked.ok(new Powered(moving, driving, battery));
        for (int step = 0; step < steps; step++) {
            now = now.then(before -> stepped(before, asked, each));
        }
        List<Servoed> turned = new ArrayList<>();
        for (Servoed one : servoed) {
            turned.add(one.step(heard.getOrDefault(one.servo(), ServoSignal.none()), dt));
        }
        Drawn<Seconds> next = loop.next(coming.next());
        return now.map(after -> new RigWorld(
                after.moving(), after.driving(), List.copyOf(turned), strays, after.battery(), loop, next));
    }

    private static Checked<Powered> stepped(Powered before, Map<DeviceName, Asked> asked, Seconds dt) {
        double volts = before.battery().volts();
        Checked<List<Moving>> after = Checked.ok(List.of());
        for (Moving one : before.moving()) {
            after = after.then(done -> one.step(asked, dt, volts).map(next -> appended(done, next)));
        }
        Checked<List<Driving>> drove = Checked.ok(List.of());
        for (Driving one : before.driving()) {
            drove = drove.then(done -> one.step(asked, dt, volts).map(next -> appended(done, next)));
        }
        Checked<List<Driving>> driven = drove;
        return after.then(moved -> driven.map(drivetrains -> {
            double draw = 0;
            for (Moving one : moved) {
                draw += one.draw();
            }
            for (Driving one : drivetrains) {
                draw += one.draw();
            }
            return new Powered(moved, drivetrains, before.battery().after(dt, draw));
        }));
    }

    private static <T> List<T> appended(List<T> before, T one) {
        List<T> after = new ArrayList<>(before);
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
        for (Driving one : driving) {
            for (DriveMotor motor : one.drivetrain().motors()) {
                HubPort.Wrote wrote = askedOf(asked, one.motor(motor)).wrote();
                HubPort.State port = one.port(motor.name());
                Count raw = one.raw(motor.name());
                reports.put(
                        motor.name(), new Reported(HubPort.reports(wrote, port, raw), HubPort.busy(wrote, port, raw)));
            }
        }
        return reports;
    }

    public Readings readings() {
        return new Readings(
                arms(),
                lifts(),
                switches(),
                rollers(),
                servos(),
                continuousServos(),
                drivetrains(),
                volts(),
                loop().value());
    }

    public List<DrivetrainReading> drivetrains() {
        List<DrivetrainReading> readings = new ArrayList<>();
        for (Driving one : driving) {
            List<DriveMotorReading> motors = new ArrayList<>();
            for (DriveMotor motor : one.drivetrain().motors()) {
                motors.add(new DriveMotorReading(
                        motor.name(),
                        motor.slot(),
                        one.applied().getOrDefault(motor.name(), Power.none()).value(),
                        one.amps().getOrDefault(motor.name(), 0.0),
                        one.busy().getOrDefault(motor.name(), false)));
            }
            RigDrivetrain.State state = one.state();
            readings.add(new DrivetrainReading(
                    one.mechanism().name(),
                    one.drivetrain().layout(),
                    state.x(),
                    state.y(),
                    StrictMath.toDegrees(state.heading()),
                    state.forward(),
                    state.left(),
                    StrictMath.toDegrees(state.turning()),
                    motors));
        }
        return readings;
    }

    public List<RollerReading> rollers() {
        List<RollerReading> readings = new ArrayList<>();
        for (Moving one : moving) {
            if (one.body() instanceof RollerBody roller) {
                readings.add(new RollerReading(
                        one.mechanism().name(),
                        roller.roller().motorName(),
                        roller.state().degrees(),
                        roller.state().rpm(),
                        one.applied().value(),
                        one.amps(),
                        one.busy()));
            }
        }
        return readings;
    }

    public List<ServoReading> servos() {
        List<ServoReading> readings = new ArrayList<>();
        for (Servoed one : servoed) {
            if (one instanceof Positioned servo) {
                readings.add(new ServoReading(
                        servo.mechanism().name(),
                        servo.servo(),
                        servo.state().commandedDegrees(),
                        servo.state().degrees()));
            }
        }
        return readings;
    }

    public List<ContinuousServoReading> continuousServos() {
        List<ContinuousServoReading> readings = new ArrayList<>();
        for (Servoed one : servoed) {
            if (one instanceof Continuous servo) {
                readings.add(new ContinuousServoReading(
                        servo.mechanism().name(),
                        servo.servo(),
                        servo.state().pulse(),
                        servo.state().rpm(),
                        servo.state().degrees()));
            }
        }
        return readings;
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
