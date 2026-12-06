package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.ToDoubleFunction;

public final class RigFile {
    public static final int FORMAT = 7;
    public static final int FITTED_DRIVETRAIN_FORMAT = 7;
    public static final int FITTED_FORMAT = 5;
    public static final int DRIVETRAIN_FORMAT = 6;
    public static final int CONDITIONS_FORMAT = 4;
    public static final int SERVOS_FORMAT = 3;
    public static final int LIFTS_FORMAT = 2;
    public static final int ARMS_ONLY_FORMAT = 1;
    public static final String KIND = "kind";
    public static final String NAME = "name";
    public static final String MOTOR = "motor";
    public static final String MOTOR_NAME = "motor_name";
    public static final String SERVO_NAME = "servo_name";
    public static final String DIRECTION = "direction";
    public static final String LOWER_SWITCH = "lower_switch";
    public static final String UPPER_SWITCH = "upper_switch";
    public static final String VOLTAGE_SENSOR = "voltage_sensor";
    public static final String RUNS_ON = "runs_on";

    public record Entry(Map<String, String> texts, Map<String, Double> numbers) {}

    private record Running(Entry rest, RunsOn runsOn) {}

    private RigFile() {}

    public static List<String> motorizedTexts() {
        return List.of(KIND, NAME, MOTOR, MOTOR_NAME, DIRECTION);
    }

    public static List<String> servoTexts() {
        return List.of(KIND, NAME, SERVO_NAME, DIRECTION);
    }

    public static List<String> switchTexts() {
        return List.of(LOWER_SWITCH, UPPER_SWITCH);
    }

    public static List<String> drivetrainTexts(DriveLayout layout) {
        List<String> texts = new ArrayList<>(List.of(KIND));
        for (DrivetrainForm.Text text : DrivetrainForm.texts(layout)) {
            texts.add(text.key());
        }
        return texts;
    }

    public static List<List<String>> drivetrainGroups(DriveLayout layout) {
        List<List<String>> groups = new ArrayList<>();
        for (DrivetrainForm.Group group : DrivetrainForm.groups(layout)) {
            groups.add(group.keys());
        }
        return groups;
    }

    public static int formatOf(Rig rig) {
        int format = rig.conditions().asBuilt() ? ARMS_ONLY_FORMAT : CONDITIONS_FORMAT;
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (runsOn(mechanism) instanceof RunsOn.Fitted) {
                format = StrictMath.max(format, FITTED_FORMAT);
            }
            if (mechanism instanceof Rig.DrivetrainMechanism) {
                boolean fitted = runsOn(mechanism) instanceof RunsOn.Fitted;
                format = StrictMath.max(format, fitted ? FITTED_DRIVETRAIN_FORMAT : DRIVETRAIN_FORMAT);
            } else if (mechanism instanceof Rig.ArmMechanism || mechanism instanceof Rig.LiftMechanism) {
                boolean liftOrSwitch = mechanism instanceof Rig.LiftMechanism
                        || !mechanism.switches().each().isEmpty();
                format = StrictMath.max(format, liftOrSwitch ? LIFTS_FORMAT : ARMS_ONLY_FORMAT);
            } else {
                format = StrictMath.max(format, SERVOS_FORMAT);
            }
        }
        return format;
    }

    private static RunsOn runsOn(Rig.Mechanism mechanism) {
        if (mechanism instanceof Rig.ArmMechanism arm) {
            return arm.arm().runsOn();
        }
        if (mechanism instanceof Rig.LiftMechanism lift) {
            return lift.lift().runsOn();
        }
        if (mechanism instanceof Rig.RollerMechanism roller) {
            return roller.roller().runsOn();
        }
        if (mechanism instanceof Rig.DrivetrainMechanism drivetrain) {
            return drivetrain.drivetrain().runsOn();
        }
        return RunsOn.physical();
    }

    public static Optional<Entry> conditions(Rig rig) {
        if (rig.conditions().asBuilt()) {
            return Optional.empty();
        }
        return Optional.of(everyCondition(rig));
    }

    public static Entry everyCondition(Rig rig) {
        RigConditions conditions = rig.conditions();
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put(VOLTAGE_SENSOR, conditions.voltageSensor().name());
        return entry(texts, RigCondition.values(), value -> conditions.value(value));
    }

    public static Checked<Rig> read(double format, Entry conditions, List<Entry> entries) {
        return read(format, entries)
                .then(rig -> conditionsOf(conditions)
                        .fold(Checked::ok, rule -> Checked.<RigConditions>rejected("conditions: " + rule))
                        .then(read -> rig.withConditions(read)));
    }

    private static Checked<RigConditions> conditionsOf(Entry entry) {
        for (String key : entry.texts().keySet()) {
            if (!key.equals(VOLTAGE_SENSOR) && !conditionNamed(key)) {
                return Checked.rejected("a rig's conditions have no " + key);
            }
        }
        for (String key : entry.numbers().keySet()) {
            if (key.equals(VOLTAGE_SENSOR)) {
                return Checked.rejected(
                        "a rig's " + key + " is text, not " + entry.numbers().get(key));
            }
            if (!conditionNamed(key)) {
                return Checked.rejected("a rig's conditions have no " + key);
            }
        }
        Map<RigCondition, Double> values = new EnumMap<>(RigCondition.class);
        for (RigCondition condition : RigCondition.values()) {
            String text = entry.texts().get(condition.asked());
            if (text != null) {
                return Checked.rejected("a rig's " + condition.asked() + " is a number, not '" + text + "'");
            }
            values.put(condition, entry.numbers().getOrDefault(condition.asked(), condition.byDefault()));
        }
        String sensor = entry.texts().get(VOLTAGE_SENSOR);
        Checked<DeviceName> named = sensor == null ? Checked.ok(DeviceName.controlHub()) : DeviceName.of(sensor);
        return named.fold(
                name -> RigConditions.of(values, name), rule -> Checked.rejected(VOLTAGE_SENSOR + ": " + rule));
    }

    private static boolean conditionNamed(String key) {
        for (RigCondition condition : RigCondition.values()) {
            if (condition.asked().equals(key)) {
                return true;
            }
        }
        return false;
    }

    public static Checked<Rig> read(double format, List<Entry> entries) {
        if (!(format >= 1 && format == StrictMath.rint(format) && Double.isFinite(format))) {
            return Checked.rejected("a rig's format is a whole number from 1, not " + format);
        }
        if (format > FORMAT) {
            return Checked.rejected("this rig is in format " + (long) format + ", newer than the " + FORMAT
                    + " this simulator reads: pull develop");
        }
        Checked<List<Rig.Mechanism>> read = Checked.ok(List.of());
        int at = 0;
        for (Entry entry : entries) {
            at++;
            int number = at;
            read = read.then(before -> mechanism(number, entry).map(one -> appended(before, one)));
        }
        return read.then(Rig::of);
    }

    public static List<Entry> entries(Rig rig) {
        List<Entry> entries = new ArrayList<>();
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (mechanism instanceof Rig.ArmMechanism arm) {
                Arm one = arm.arm();
                entries.add(fitted(
                        entry(
                                motorized(MechanismKind.ARM, arm, one.motor(), one.motorName(), one.direction()),
                                ArmValue.values(),
                                value -> one.value(value)),
                        one.runsOn()));
            } else if (mechanism instanceof Rig.LiftMechanism lift) {
                Lift one = lift.lift();
                entries.add(fitted(
                        entry(
                                motorized(MechanismKind.LIFT, lift, one.motor(), one.motorName(), one.direction()),
                                LiftValue.values(),
                                value -> one.value(value)),
                        one.runsOn()));
            } else if (mechanism instanceof Rig.RollerMechanism roller) {
                Roller one = roller.roller();
                Map<String, String> texts = named(MechanismKind.ROLLER, roller);
                texts.put(MOTOR, one.motor().label());
                texts.put(MOTOR_NAME, one.motorName().name());
                texts.put(DIRECTION, one.direction().asked());
                entries.add(fitted(entry(texts, RollerValue.values(), value -> one.value(value)), one.runsOn()));
            } else if (mechanism instanceof Rig.ServoMechanism servo) {
                PositionServo one = servo.servo();
                entries.add(entry(
                        servoed(MechanismKind.SERVO, servo, one.servoName(), one.direction()),
                        PositionServoValue.values(),
                        value -> one.value(value)));
            } else if (mechanism instanceof Rig.ContinuousServoMechanism servo) {
                ContinuousServo one = servo.servo();
                entries.add(entry(
                        servoed(MechanismKind.CONTINUOUS_SERVO, servo, one.servoName(), one.direction()),
                        ContinuousServoValue.values(),
                        value -> one.value(value)));
            } else if (mechanism instanceof Rig.DrivetrainMechanism drivetrain) {
                entries.add(fitted(entry(drivetrain), drivetrain.drivetrain().runsOn()));
            }
        }
        return entries;
    }

    private static Entry fitted(Entry entry, RunsOn runsOn) {
        if (runsOn instanceof RunsOn.Fitted fitted) {
            Map<String, String> texts = new LinkedHashMap<>(entry.texts());
            texts.put(RUNS_ON, fitted.asked());
            Map<String, Double> numbers = new LinkedHashMap<>(entry.numbers());
            for (FittedValue value : FittedValue.values()) {
                numbers.put(value.asked(), fitted.value(value));
            }
            return new Entry(texts, numbers);
        }
        return entry;
    }

    private static Checked<Running> running(String a, Entry entry) {
        Map<String, String> texts = new LinkedHashMap<>(entry.texts());
        Map<String, Double> numbers = new LinkedHashMap<>(entry.numbers());
        Double numbered = numbers.remove(RUNS_ON);
        if (numbered != null) {
            return Checked.rejected(a + "'s " + RUNS_ON + " is text, not " + numbered);
        }
        String asked = texts.remove(RUNS_ON);
        if (asked != null && !asked.equals(RunsOn.PHYSICAL) && !asked.equals(RunsOn.FITTED)) {
            return RunsOn.named(asked, new EnumMap<>(FittedValue.class)).map(runsOn -> new Running(entry, runsOn));
        }
        boolean fitted = RunsOn.FITTED.equals(asked);
        Map<FittedValue, Double> values = new EnumMap<>(FittedValue.class);
        for (FittedValue value : FittedValue.values()) {
            String text = texts.remove(value.asked());
            Double number = numbers.remove(value.asked());
            if (!fitted && (text != null || number != null)) {
                return Checked.rejected(a + " running on " + RunsOn.PHYSICAL + " values has no " + value.asked());
            }
            if (fitted && text != null) {
                return Checked.rejected(a + "'s " + value.asked() + " is a number, not '" + text + "'");
            }
            if (fitted && number == null) {
                return Checked.rejected(a + " running on " + RunsOn.FITTED + " values has a " + value.asked());
            }
            if (number != null) {
                values.put(value, number);
            }
        }
        Entry rest = new Entry(texts, numbers);
        return RunsOn.named(asked == null ? RunsOn.PHYSICAL : asked, values).map(runsOn -> new Running(rest, runsOn));
    }

    private static Entry entry(Rig.DrivetrainMechanism mechanism) {
        RigDrivetrain drivetrain = mechanism.drivetrain();
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put(KIND, drivetrain.layout().kind().asked());
        texts.put(NAME, mechanism.name().name());
        texts.put(MOTOR, drivetrain.motor().label());
        for (DriveMotor one : drivetrain.motors()) {
            texts.put(one.slot().asked(), one.name().name());
            texts.put(one.slot().directionAsked(), one.direction().asked());
        }
        drivetrain.imu().ifPresent(imu -> {
            texts.put(RigImu.NAME, imu.name().name());
            texts.put(RigImu.LOGO, imu.mounting().logo().name());
            texts.put(RigImu.USB, imu.mounting().usb().name());
        });
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (DriveValue value : DriveValue.values()) {
            numbers.put(value.asked(), drivetrain.value(value));
        }
        for (RigDeadWheel wheel : drivetrain.deadWheels()) {
            texts.put(wheel.place().key(DeadWheelPlace.PORT), wheel.port().name());
            texts.put(
                    wheel.place().key(DeadWheelPlace.DIRECTION), wheel.counts().asked());
            numbers.put(DeadWheelValue.inPerTick(wheel.place()).asked(), wheel.inPerTick());
            numbers.put(DeadWheelValue.offset(wheel.place()).asked(), wheel.offsetMetres());
        }
        return new Entry(texts, numbers);
    }

    private static Map<String, String> named(MechanismKind kind, Rig.Mechanism mechanism) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put(KIND, kind.asked());
        texts.put(NAME, mechanism.name().name());
        return texts;
    }

    private static Map<String, String> motorized(
            MechanismKind kind,
            Rig.Mechanism mechanism,
            RevMotor motor,
            DeviceName motorName,
            RaiseDirection direction) {
        Map<String, String> texts = named(kind, mechanism);
        texts.put(MOTOR, motor.label());
        texts.put(MOTOR_NAME, motorName.name());
        texts.put(DIRECTION, direction.asked());
        mechanism.switches().lower().ifPresent(name -> texts.put(LOWER_SWITCH, name.name()));
        mechanism.switches().upper().ifPresent(name -> texts.put(UPPER_SWITCH, name.name()));
        return texts;
    }

    private static Map<String, String> servoed(
            MechanismKind kind, Rig.Mechanism mechanism, DeviceName servoName, TurnDirection direction) {
        Map<String, String> texts = named(kind, mechanism);
        texts.put(SERVO_NAME, servoName.name());
        texts.put(DIRECTION, direction.asked());
        return texts;
    }

    private static <V extends MechanismValue> Entry entry(
            Map<String, String> texts, V[] values, ToDoubleFunction<V> valueOf) {
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (V value : values) {
            numbers.put(value.asked(), valueOf.applyAsDouble(value));
        }
        return new Entry(texts, numbers);
    }

    private static Checked<Rig.Mechanism> mechanism(int number, Entry entry) {
        String kind = entry.texts().get(KIND);
        if (kind == null) {
            return Checked.rejected("mechanism " + number + ": a mechanism has a " + KIND);
        }
        String name = entry.texts().get(NAME);
        String which = "mechanism " + number + (name == null ? "" : " (" + name + ")") + ": ";
        return MechanismKind.named(kind)
                .fold(
                        known -> (switch (known) {
                                    case ARM -> arm(entry);
                                    case LIFT -> lift(entry);
                                    case ROLLER -> roller(entry);
                                    case SERVO -> servo(entry);
                                    case CONTINUOUS_SERVO -> continuousServo(entry);
                                    case MECANUM -> drivetrain(DriveLayout.MECANUM, entry);
                                    case TANK -> drivetrain(DriveLayout.TANK, entry);
                                })
                                .fold(Checked::ok, rule -> Checked.rejected(which + rule)),
                        rule -> Checked.rejected("mechanism " + number + ": " + rule));
    }

    private static Checked<Rig.Mechanism> arm(Entry given) {
        return running("an arm", given).then(running -> arm(running.rest(), running.runsOn()));
    }

    private static Checked<Rig.Mechanism> arm(Entry entry, RunsOn runsOn) {
        Checked<Entry> whole = whole("an arm", entry, motorizedTexts(), switchTexts(), ArmValue.values());
        if (whole instanceof Checked.Rejected<Entry> rejected) {
            return Checked.rejected(rejected.rule());
        }
        Map<ArmValue, Double> values = new EnumMap<>(ArmValue.class);
        for (ArmValue value : ArmValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> RevMotor.named(entry.texts().getOrDefault(MOTOR, text))
                        .then(motor -> RaiseDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                                .then(direction -> DeviceName.of(entry.texts().getOrDefault(MOTOR_NAME, text))
                                        .then(motorName -> Arm.of(motor, values, motorName, direction))
                                        .map(arm -> arm.runningOn(runsOn)))
                                .then(arm ->
                                        switches(entry).map(switches -> new Rig.ArmMechanism(name, arm, switches)))));
    }

    private static Checked<Rig.Mechanism> lift(Entry given) {
        return running("a lift", given).then(running -> lift(running.rest(), running.runsOn()));
    }

    private static Checked<Rig.Mechanism> lift(Entry entry, RunsOn runsOn) {
        Checked<Entry> whole = whole("a lift", entry, motorizedTexts(), switchTexts(), LiftValue.values());
        if (whole instanceof Checked.Rejected<Entry> rejected) {
            return Checked.rejected(rejected.rule());
        }
        Map<LiftValue, Double> values = new EnumMap<>(LiftValue.class);
        for (LiftValue value : LiftValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> RevMotor.named(entry.texts().getOrDefault(MOTOR, text))
                        .then(motor -> RaiseDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                                .then(direction -> DeviceName.of(entry.texts().getOrDefault(MOTOR_NAME, text))
                                        .then(motorName -> Lift.of(motor, values, motorName, direction))
                                        .map(lift -> lift.runningOn(runsOn)))
                                .then(lift ->
                                        switches(entry).map(switches -> new Rig.LiftMechanism(name, lift, switches)))));
    }

    private static Checked<Rig.Mechanism> roller(Entry given) {
        return running("a roller", given).then(running -> roller(running.rest(), running.runsOn()));
    }

    private static Checked<Rig.Mechanism> roller(Entry entry, RunsOn runsOn) {
        Checked<Entry> whole = whole("a roller", entry, motorizedTexts(), List.of(), RollerValue.values());
        if (whole instanceof Checked.Rejected<Entry> rejected) {
            return Checked.rejected(rejected.rule());
        }
        Map<RollerValue, Double> values = new EnumMap<>(RollerValue.class);
        for (RollerValue value : RollerValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> RevMotor.named(entry.texts().getOrDefault(MOTOR, text))
                        .then(motor -> TurnDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                                .then(direction -> DeviceName.of(entry.texts().getOrDefault(MOTOR_NAME, text))
                                        .then(motorName -> Roller.of(motor, values, motorName, direction))
                                        .map(roller -> roller.runningOn(runsOn))))
                        .map(roller -> new Rig.RollerMechanism(name, roller)));
    }

    private static Checked<Rig.Mechanism> servo(Entry entry) {
        Checked<Entry> whole = whole("a servo", entry, servoTexts(), List.of(), PositionServoValue.values());
        if (whole instanceof Checked.Rejected<Entry> rejected) {
            return Checked.rejected(rejected.rule());
        }
        Map<PositionServoValue, Double> values = new EnumMap<>(PositionServoValue.class);
        for (PositionServoValue value : PositionServoValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> TurnDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                        .then(direction -> DeviceName.of(entry.texts().getOrDefault(SERVO_NAME, text))
                                .then(servoName -> PositionServo.of(values, servoName, direction)))
                        .map(servo -> new Rig.ServoMechanism(name, servo)));
    }

    private static Checked<Rig.Mechanism> continuousServo(Entry entry) {
        Checked<Entry> whole =
                whole("a continuous servo", entry, servoTexts(), List.of(), ContinuousServoValue.values());
        if (whole instanceof Checked.Rejected<Entry> rejected) {
            return Checked.rejected(rejected.rule());
        }
        Map<ContinuousServoValue, Double> values = new EnumMap<>(ContinuousServoValue.class);
        for (ContinuousServoValue value : ContinuousServoValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> TurnDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                        .then(direction -> DeviceName.of(entry.texts().getOrDefault(SERVO_NAME, text))
                                .then(servoName -> ContinuousServo.of(values, servoName, direction)))
                        .map(servo -> new Rig.ContinuousServoMechanism(name, servo)));
    }

    private static Checked<Rig.Mechanism> drivetrain(DriveLayout layout, Entry given) {
        return running(called(layout), given).then(running -> drivetrain(layout, running.rest(), running.runsOn()));
    }

    private static String called(DriveLayout layout) {
        return "a " + layout.kind().label().toLowerCase(Locale.ROOT);
    }

    private static Checked<Rig.Mechanism> drivetrain(DriveLayout layout, Entry entry, RunsOn runsOn) {
        String a = called(layout);
        List<String> texts = drivetrainTexts(layout);
        List<String> numbers = new ArrayList<>();
        for (DriveValue value : DriveValue.values()) {
            numbers.add(value.asked());
        }
        List<String> optionalTexts = new ArrayList<>();
        List<String> optionalNumbers = new ArrayList<>();
        for (DrivetrainForm.Group group : DrivetrainForm.groups(layout)) {
            for (DrivetrainForm.Text optional : group.texts()) {
                optionalTexts.add(optional.key());
            }
            for (MechanismValue optional : group.values()) {
                optionalNumbers.add(optional.asked());
            }
        }
        Set<String> given = new LinkedHashSet<>(entry.texts().keySet());
        given.addAll(entry.numbers().keySet());
        for (String key : given) {
            if (!texts.contains(key)
                    && !numbers.contains(key)
                    && !optionalTexts.contains(key)
                    && !optionalNumbers.contains(key)) {
                return Checked.rejected(a + " has no " + key);
            }
        }
        List<String> allTexts = new ArrayList<>(texts);
        allTexts.addAll(optionalTexts);
        for (String key : allTexts) {
            Double number = entry.numbers().get(key);
            if (number != null) {
                return Checked.rejected(a + "'s " + key + " is text, not " + number);
            }
        }
        List<String> allNumbers = new ArrayList<>(numbers);
        allNumbers.addAll(optionalNumbers);
        for (String key : allNumbers) {
            String text = entry.texts().get(key);
            if (text != null) {
                return Checked.rejected(a + "'s " + key + " is a number, not '" + text + "'");
            }
        }
        for (String key : texts) {
            if (!entry.texts().containsKey(key)) {
                return Checked.rejected(a + " has a " + key);
            }
        }
        for (String key : numbers) {
            if (!entry.numbers().containsKey(key)) {
                return Checked.rejected(a + " has a " + key);
            }
        }
        for (List<String> group : drivetrainGroups(layout)) {
            String present = null;
            String missing = null;
            for (String key : group) {
                if (given.contains(key)) {
                    present = present == null ? key : present;
                } else {
                    missing = missing == null ? key : missing;
                }
            }
            if (present != null && missing != null) {
                return Checked.rejected(a + " has a " + missing + " with its " + present);
            }
        }
        Map<DriveValue, Double> values = new EnumMap<>(DriveValue.class);
        for (DriveValue value : DriveValue.values()) {
            values.put(value, entry.numbers().getOrDefault(value.asked(), value.byDefault()));
        }
        String text = "";
        Checked<List<DriveMotor>> motors = Checked.ok(List.of());
        for (DriveSlot slot : DriveSlot.values()) {
            String named = entry.texts().get(slot.asked());
            if (named != null && layout.holds(slot)) {
                motors = motors.then(before -> DeviceName.of(named)
                        .fold(Checked::ok, rule -> Checked.<DeviceName>rejected(slot.asked() + ": " + rule))
                        .then(name -> DriveDirection.named(entry.texts().getOrDefault(slot.directionAsked(), text))
                                .fold(
                                        Checked::ok,
                                        rule -> Checked.<DriveDirection>rejected(slot.directionAsked() + ": " + rule))
                                .map(direction -> appended(before, new DriveMotor(slot, name, direction)))));
            }
        }
        Checked<List<RigDeadWheel>> deadWheels = Checked.ok(List.of());
        for (DeadWheelPlace place : DeadWheelPlace.values()) {
            String port = entry.texts().get(place.key(DeadWheelPlace.PORT));
            if (port != null) {
                deadWheels = deadWheels.then(before -> DeviceName.of(port)
                        .fold(
                                Checked::ok,
                                rule -> Checked.<DeviceName>rejected(place.key(DeadWheelPlace.PORT) + ": " + rule))
                        .then(name -> DeadWheelCount.named(
                                        entry.texts().getOrDefault(place.key(DeadWheelPlace.DIRECTION), text))
                                .fold(
                                        Checked::ok,
                                        rule -> Checked.<DeadWheelCount>rejected(
                                                place.key(DeadWheelPlace.DIRECTION) + ": " + rule))
                                .then(counts -> RigDeadWheel.of(
                                        place,
                                        name,
                                        entry.numbers()
                                                .getOrDefault(
                                                        DeadWheelValue.inPerTick(place)
                                                                .asked(),
                                                        DeadWheelValue.inPerTick(place)
                                                                .byDefault()),
                                        entry.numbers()
                                                .getOrDefault(
                                                        DeadWheelValue.offset(place)
                                                                .asked(),
                                                        DeadWheelValue.offset(place)
                                                                .byDefault()),
                                        counts)))
                        .map(wheel -> appended(before, wheel)));
            }
        }
        Checked<Optional<RigImu>> imu = imu(entry);
        Checked<List<DriveMotor>> allMotors = motors;
        Checked<List<RigDeadWheel>> allDeadWheels = deadWheels;
        return MechanismName.of(entry.texts().getOrDefault(NAME, text))
                .then(name -> RevMotor.named(entry.texts().getOrDefault(MOTOR, text))
                        .then(motor -> allMotors.then(driven -> imu.then(sensed -> allDeadWheels.then(
                                rolling -> RigDrivetrain.of(layout, motor, values, driven, sensed, rolling)
                                        .map(drivetrain -> drivetrain.runningOn(runsOn))))))
                        .map(drivetrain -> new Rig.DrivetrainMechanism(name, drivetrain)));
    }

    private static Checked<Optional<RigImu>> imu(Entry entry) {
        String named = entry.texts().get(RigImu.NAME);
        if (named == null) {
            return Checked.ok(Optional.empty());
        }
        String text = "";
        return DeviceName.of(named)
                .fold(Checked::ok, rule -> Checked.<DeviceName>rejected(RigImu.NAME + ": " + rule))
                .then(name -> Facing.named(entry.texts().getOrDefault(RigImu.LOGO, text))
                        .then(logo -> Facing.named(entry.texts().getOrDefault(RigImu.USB, text))
                                .then(usb -> HubMounting.of(logo, usb)))
                        .map(mounting -> Optional.of(new RigImu(name, mounting))));
    }

    private static Checked<LimitSwitches> switches(Entry entry) {
        return switchAt(entry, LOWER_SWITCH)
                .then(lower -> switchAt(entry, UPPER_SWITCH).map(upper -> new LimitSwitches(lower, upper)));
    }

    private static Checked<Optional<DeviceName>> switchAt(Entry entry, String key) {
        String named = entry.texts().get(key);
        if (named == null) {
            return Checked.ok(Optional.empty());
        }
        return DeviceName.of(named)
                .fold(name -> Checked.ok(Optional.of(name)), rule -> Checked.rejected(key + ": " + rule));
    }

    private static Checked<Entry> whole(
            String a, Entry entry, List<String> texts, List<String> optional, MechanismValue[] values) {
        List<String> numbers = new ArrayList<>();
        for (MechanismValue value : values) {
            numbers.add(value.asked());
        }
        Set<String> given = new LinkedHashSet<>(entry.texts().keySet());
        given.addAll(entry.numbers().keySet());
        for (String key : given) {
            if (!texts.contains(key) && !optional.contains(key) && !numbers.contains(key)) {
                return Checked.rejected(a + " has no " + key);
            }
        }
        for (String key : optional) {
            Double number = entry.numbers().get(key);
            if (number != null) {
                return Checked.rejected(a + "'s " + key + " is text, not " + number);
            }
        }
        for (String key : texts) {
            Double number = entry.numbers().get(key);
            if (number != null) {
                return Checked.rejected(a + "'s " + key + " is text, not " + number);
            }
            if (!entry.texts().containsKey(key)) {
                return Checked.rejected(a + " has a " + key);
            }
        }
        for (String key : numbers) {
            String text = entry.texts().get(key);
            if (text != null) {
                return Checked.rejected(a + "'s " + key + " is a number, not '" + text + "'");
            }
            if (!entry.numbers().containsKey(key)) {
                return Checked.rejected(a + " has a " + key);
            }
        }
        return Checked.ok(entry);
    }

    private static <T> List<T> appended(List<T> before, T one) {
        List<T> after = new ArrayList<>(before);
        after.add(one);
        return after;
    }
}
