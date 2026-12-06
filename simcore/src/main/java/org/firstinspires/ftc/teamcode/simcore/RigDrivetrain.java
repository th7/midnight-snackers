package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;

public final class RigDrivetrain {
    public static final double LONGEST_SUBSTEP_SECONDS = 0.001;
    private static final int MOST_SUBSTEPS = 10000;
    private static final double METRES_PER_INCH = 0.0254;
    private static final double WHOLE_TURN = 2 * StrictMath.PI;

    private final DriveLayout layout;
    private final RevMotor motor;
    private final EnumMap<DriveValue, Double> values;
    private final List<DriveMotor> motors;
    private final Optional<RigImu> imu;
    private final List<RigDeadWheel> deadWheels;
    private final RunsOn runsOn;

    public static final class State {
        private final double x;
        private final double y;
        private final double heading;
        private final double forward;
        private final double left;
        private final double turning;
        private final EnumMap<DriveSlot, Double> rolled;
        private final EnumMap<DeadWheelPlace, DeadWheels> deadWheels;

        private State(
                double x,
                double y,
                double heading,
                double forward,
                double left,
                double turning,
                EnumMap<DriveSlot, Double> rolled,
                EnumMap<DeadWheelPlace, DeadWheels> deadWheels) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.forward = forward;
            this.left = left;
            this.turning = turning;
            this.rolled = rolled;
            this.deadWheels = deadWheels;
        }

        public double x() {
            return x;
        }

        public double y() {
            return y;
        }

        public double heading() {
            return heading;
        }

        public double forward() {
            return forward;
        }

        public double left() {
            return left;
        }

        public double turning() {
            return turning;
        }

        double rolled(DriveSlot slot) {
            return rolled.getOrDefault(slot, 0.0);
        }
    }

    public record Stepped(State state, Map<DeviceName, Double> amps) {
        public Stepped {
            amps = new HashMap<>(amps);
        }
    }

    private record Contact(double ahead, double aside, double around, List<DriveMotor> motors) {
        double speed(double forward, double left, double turning) {
            return ahead * forward + aside * left + around * turning;
        }
    }

    private RigDrivetrain(
            DriveLayout layout,
            RevMotor motor,
            EnumMap<DriveValue, Double> values,
            List<DriveMotor> motors,
            Optional<RigImu> imu,
            List<RigDeadWheel> deadWheels,
            RunsOn runsOn) {
        this.layout = layout;
        this.motor = motor;
        this.values = values;
        this.motors = motors;
        this.imu = imu;
        this.deadWheels = deadWheels;
        this.runsOn = runsOn;
    }

    public static RigDrivetrain byDefault(DriveLayout layout) {
        List<DriveMotor> motors = new ArrayList<>();
        for (DriveSlot slot : layout.needed()) {
            if (DeviceName.of(slot.nameByDefault()) instanceof Checked.Ok<DeviceName> named) {
                motors.add(new DriveMotor(slot, named.value(), slot.directionByDefault()));
            }
        }
        EnumMap<DriveValue, Double> values = new EnumMap<>(DriveValue.class);
        for (DriveValue value : DriveValue.values()) {
            values.put(value, value.byDefault());
        }
        return new RigDrivetrain(
                layout, RevMotor.HD_HEX, values, List.copyOf(motors), Optional.empty(), List.of(), RunsOn.physical());
    }

    public static Checked<RigDrivetrain> of(
            DriveLayout layout,
            RevMotor motor,
            Map<DriveValue, Double> given,
            List<DriveMotor> motors,
            Optional<RigImu> imu,
            List<RigDeadWheel> deadWheels) {
        EnumMap<DriveValue, Double> values = new EnumMap<>(DriveValue.class);
        for (DriveValue value : DriveValue.values()) {
            Double asked = given.get(value);
            Checked<Double> admitted = value.admits(asked == null ? value.byDefault() : asked);
            if (admitted instanceof Checked.Rejected<Double> rejected) {
                return Checked.rejected(rejected.rule());
            }
            values.put(value, admitted.orElse(value.byDefault()));
        }
        EnumMap<DriveSlot, DriveMotor> bySlot = new EnumMap<>(DriveSlot.class);
        for (DriveMotor one : motors) {
            if (!layout.holds(one.slot())) {
                return Checked.rejected(
                        "a " + called(layout) + " has no " + one.slot().asked() + " motor");
            }
            if (bySlot.put(one.slot(), one) != null) {
                return Checked.rejected("a drivetrain has one " + one.slot().asked() + " motor, not two");
            }
        }
        for (DriveSlot slot : layout.needed()) {
            if (!bySlot.containsKey(slot)) {
                return Checked.rejected("a " + called(layout) + " has a " + slot.asked() + " motor");
            }
        }
        List<DriveMotor> ordered = new ArrayList<>(bySlot.values());
        List<DeviceName> ports = new ArrayList<>();
        for (DriveMotor one : ordered) {
            ports.add(one.name());
        }
        EnumMap<DeadWheelPlace, RigDeadWheel> byPlace = new EnumMap<>(DeadWheelPlace.class);
        Map<DeviceName, DeadWheelPlace> portsTaken = new HashMap<>();
        for (RigDeadWheel wheel : deadWheels) {
            if (byPlace.put(wheel.place(), wheel) != null) {
                return Checked.rejected(
                        "a drivetrain has one " + wheel.place().label().toLowerCase(Locale.ROOT) + " at most, not two");
            }
            if (!ports.contains(wheel.port())) {
                return Checked.rejected("the " + wheel.place().label().toLowerCase(Locale.ROOT)
                        + " is read on the encoder port of one of the drivetrain's motors, " + ports + ", not on '"
                        + wheel.port() + "'");
            }
            DeadWheelPlace already = portsTaken.putIfAbsent(wheel.port(), wheel.place());
            if (already != null) {
                return Checked.rejected(
                        "the dead wheels are read on different encoder ports, not both on '" + wheel.port() + "'");
            }
        }
        return Checked.ok(new RigDrivetrain(
                layout, motor, values, List.copyOf(ordered), imu, List.copyOf(byPlace.values()), RunsOn.physical()));
    }

    public DriveLayout layout() {
        return layout;
    }

    public RevMotor motor() {
        return motor;
    }

    public double value(DriveValue value) {
        return values.getOrDefault(value, value.byDefault());
    }

    public List<DriveMotor> motors() {
        return motors;
    }

    public Optional<RigImu> imu() {
        return imu;
    }

    public List<RigDeadWheel> deadWheels() {
        return deadWheels;
    }

    public RunsOn runsOn() {
        return runsOn;
    }

    public RigDrivetrain runningOn(RunsOn changed) {
        return new RigDrivetrain(layout, motor, values, motors, imu, deadWheels, changed);
    }

    public Optional<RigDeadWheel> deadWheel(DeadWheelPlace place) {
        for (RigDeadWheel wheel : deadWheels) {
            if (wheel.place() == place) {
                return Optional.of(wheel);
            }
        }
        return Optional.empty();
    }

    public State start() {
        EnumMap<DeadWheelPlace, DeadWheels> rolling = new EnumMap<>(DeadWheelPlace.class);
        for (RigDeadWheel wheel : deadWheels) {
            double offsetInches = wheel.offsetMetres() / METRES_PER_INCH;
            if (DeadWheels.at(
                            wheel.inPerTick(),
                            wheel.place() == DeadWheelPlace.PARALLEL ? offsetInches : 0,
                            wheel.place() == DeadWheelPlace.PERPENDICULAR ? offsetInches : 0,
                            wheel.counts().sense(),
                            wheel.counts().sense())
                    instanceof Checked.Ok<DeadWheels> at) {
                rolling.put(wheel.place(), at.value());
            }
        }
        return new State(0, 0, 0, 0, 0, 0, new EnumMap<>(DriveSlot.class), rolling);
    }

    public Stepped step(State state, Map<DeviceName, MotorDrive> drives, Seconds dt) {
        return step(state, drives, dt, Stray.none());
    }

    public Stepped step(State state, Map<DeviceName, MotorDrive> drives, Seconds dt, Stray stray) {
        int substeps = Axis.substeps(dt, LONGEST_SUBSTEP_SECONDS, MOST_SUBSTEPS);
        double h = dt.value() / substeps;
        State now = state;
        for (int substep = 0; substep < substeps; substep++) {
            now = substep(now, drives, h, stray);
        }
        Map<DeviceName, Double> amps = new HashMap<>();
        for (Contact contact : contacts()) {
            double speed = contact.speed(now.forward, now.left, now.turning);
            for (DriveMotor one : contact.motors()) {
                MotorDrive drive = drives.getOrDefault(one.name(), MotorDrive.driven(0));
                double rolling = one.direction().sign() * speed;
                if (runsOn instanceof RunsOn.Fitted fitted) {
                    amps.put(
                            one.name(),
                            Fitting.of(fitted.feedforward(), stray)
                                    .amps(motor, drive, rolling * ticksPerMetre(), stray));
                } else if (drive instanceof MotorDrive.Driven driven) {
                    amps.put(one.name(), stray.amps(motor, driven.volts(), rolling * gearOverRadius()));
                } else {
                    amps.put(one.name(), 0.0);
                }
            }
        }
        return new Stepped(now, amps);
    }

    public Count count(State state, DeviceName port) {
        for (RigDeadWheel wheel : deadWheels) {
            if (wheel.port().equals(port)) {
                DeadWheels rolling = state.deadWheels.get(wheel.place());
                if (rolling == null) {
                    return Count.none();
                }
                DeadWheels.Counts counts = rolling.counts(new Twist(
                        new Vec2(state.forward / METRES_PER_INCH, state.left / METRES_PER_INCH), state.turning));
                return wheel.place() == DeadWheelPlace.PARALLEL ? counts.par() : counts.perp();
            }
        }
        for (Contact contact : contacts()) {
            for (DriveMotor one : contact.motors()) {
                if (one.name().equals(port)) {
                    double ticksPerMetre = one.direction().sign() * ticksPerMetre();
                    return new Count(
                            state.rolled(one.slot()) * ticksPerMetre,
                            contact.speed(state.forward, state.left, state.turning) * ticksPerMetre);
                }
            }
        }
        return Count.none();
    }

    private State substep(State state, Map<DeviceName, MotorDrive> drives, double h, Stray stray) {
        List<Contact> contacts = contacts();
        double share = value(DriveValue.MASS) * stray.mass() / StrictMath.max(1, contacts.size());
        double gearOverRadius = gearOverRadius();
        double damping = gearOverRadius * gearOverRadius * stray.damping(motor);
        Traction traction =
                Traction.of(value(DriveValue.TRACTION) / METRES_PER_INCH).orElse(Traction.unlimited());
        double ahead = 0;
        double aheadSquared = 0;
        double aside = 0;
        double asideSquared = 0;
        double around = 0;
        double aroundSquared = 0;
        for (Contact contact : contacts) {
            double speed = contact.speed(state.forward, state.left, state.turning);
            double asked = runsOn instanceof RunsOn.Fitted fitted
                    ? fitted(contact, speed, drives, h, Fitting.of(fitted.feedforward(), stray))
                    : physical(contact, speed, drives, h, stray, share, damping);
            double given = traction.gives(asked / METRES_PER_INCH) * METRES_PER_INCH;
            ahead += contact.ahead() * given;
            aheadSquared += contact.ahead() * contact.ahead();
            aside += contact.aside() * given;
            asideSquared += contact.aside() * contact.aside();
            around += contact.around() * given;
            aroundSquared += contact.around() * contact.around();
        }
        double forward = state.forward + (aheadSquared > 0 ? ahead / aheadSquared : 0) * h;
        double left = state.left + (asideSquared > 0 ? aside / asideSquared : 0) * h;
        double turning = state.turning + (aroundSquared > 0 ? around / aroundSquared : 0) * h;
        double meanForward = (state.forward + forward) / 2;
        double meanLeft = (state.left + left) / 2;
        double meanTurning = (state.turning + turning) / 2;
        double midway = state.heading + meanTurning * h / 2;
        double cos = StrictMath.cos(midway);
        double sin = StrictMath.sin(midway);
        EnumMap<DriveSlot, Double> rolled = new EnumMap<>(state.rolled);
        for (Contact contact : contacts) {
            double along = contact.speed(meanForward, meanLeft, meanTurning) * h;
            for (DriveMotor one : contact.motors()) {
                rolled.put(one.slot(), state.rolled(one.slot()) + along);
            }
        }
        Twist moved =
                new Twist(new Vec2(meanForward * h / METRES_PER_INCH, meanLeft * h / METRES_PER_INCH), meanTurning * h);
        EnumMap<DeadWheelPlace, DeadWheels> deadWheels = new EnumMap<>(DeadWheelPlace.class);
        for (Map.Entry<DeadWheelPlace, DeadWheels> rolling : state.deadWheels.entrySet()) {
            deadWheels.put(rolling.getKey(), rolling.getValue().moved(moved));
        }
        return new State(
                state.x + (meanForward * cos - meanLeft * sin) * h,
                state.y + (meanForward * sin + meanLeft * cos) * h,
                state.heading + meanTurning * h,
                forward,
                left,
                turning,
                rolled,
                deadWheels);
    }

    private double physical(
            Contact contact,
            double speed,
            Map<DeviceName, MotorDrive> drives,
            double h,
            Stray stray,
            double share,
            double damping) {
        double pushed = 0;
        double held = 0;
        for (DriveMotor one : contact.motors()) {
            MotorDrive drive = drives.getOrDefault(one.name(), MotorDrive.driven(0));
            if (drive instanceof MotorDrive.Driven driven) {
                pushed += one.direction().sign() * gearOverRadius() * stray.torque(motor, driven.volts(), 0);
                held += damping;
            }
        }
        if (held > 0) {
            double settled = pushed / held;
            double after = settled + (speed - settled) * StrictMath.exp(-held * h / share);
            return (after - speed) / h;
        }
        return pushed / share;
    }

    private double fitted(
            Contact contact, double speed, Map<DeviceName, MotorDrive> drives, double h, Fitting fitting) {
        double ticksPerMetre = ticksPerMetre();
        double gained = 0;
        for (DriveMotor one : contact.motors()) {
            double sign = one.direction().sign();
            MotorDrive drive = drives.getOrDefault(one.name(), MotorDrive.driven(0));
            gained += sign * fitting.sped(sign * speed * ticksPerMetre, drive, h) / ticksPerMetre - speed;
        }
        return gained / StrictMath.max(1, contact.motors().size()) / h;
    }

    private List<Contact> contacts() {
        List<Contact> contacts = new ArrayList<>();
        if (layout == DriveLayout.MECANUM) {
            double reach = (value(DriveValue.TRACK_WIDTH) + value(DriveValue.WHEELBASE)) / 2;
            for (DriveMotor one : motors) {
                contacts.add(new Contact(1, one.slot().strafes(), one.slot().side() * reach, List.of(one)));
            }
            return contacts;
        }
        double half = value(DriveValue.TRACK_WIDTH) / 2;
        for (int side : new int[] {-1, 1}) {
            List<DriveMotor> onThisSide = new ArrayList<>();
            for (DriveMotor one : motors) {
                if (one.slot().side() == side) {
                    onThisSide.add(one);
                }
            }
            contacts.add(new Contact(1, 0, side * half, List.copyOf(onThisSide)));
        }
        return contacts;
    }

    private static String called(DriveLayout layout) {
        return layout.kind().label().toLowerCase(Locale.ROOT);
    }

    private double ticksPerMetre() {
        return gearOverRadius() * motor.countsPerTurn() / WHOLE_TURN;
    }

    private double gearOverRadius() {
        return value(DriveValue.GEAR_RATIO) / (value(DriveValue.WHEEL_DIAMETER) / 2);
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof RigDrivetrain that
                && layout == that.layout
                && motor == that.motor
                && values.equals(that.values)
                && motors.equals(that.motors)
                && imu.equals(that.imu)
                && deadWheels.equals(that.deadWheels)
                && runsOn.equals(that.runsOn);
    }

    @Override
    public int hashCode() {
        return (values.hashCode() * 31 + motors.hashCode()) * 31 + layout.hashCode();
    }

    @Override
    public String toString() {
        return "a " + called(layout) + " on " + motor.label() + " " + motors + " " + values
                + imu.map(one -> " with an IMU " + one).orElse("") + " " + deadWheels + " on " + runsOn;
    }
}
