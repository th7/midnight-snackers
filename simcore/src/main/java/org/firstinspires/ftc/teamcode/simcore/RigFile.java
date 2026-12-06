package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.ToDoubleFunction;

public final class RigFile {
    public static final int FORMAT = 4;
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

    public record Entry(Map<String, String> texts, Map<String, Double> numbers) {}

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

    public static int formatOf(Rig rig) {
        int format = ARMS_ONLY_FORMAT;
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (mechanism instanceof Rig.ArmMechanism || mechanism instanceof Rig.LiftMechanism) {
                boolean liftOrSwitch = mechanism instanceof Rig.LiftMechanism
                        || !mechanism.switches().each().isEmpty();
                format = StrictMath.max(format, liftOrSwitch ? LIFTS_FORMAT : ARMS_ONLY_FORMAT);
            } else {
                format = StrictMath.max(format, SERVOS_FORMAT);
            }
        }
        return rig.conditions().asBuilt() ? format : CONDITIONS_FORMAT;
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
                entries.add(entry(
                        motorized(MechanismKind.ARM, arm, one.motor(), one.motorName(), one.direction()),
                        ArmValue.values(),
                        value -> one.value(value)));
            } else if (mechanism instanceof Rig.LiftMechanism lift) {
                Lift one = lift.lift();
                entries.add(entry(
                        motorized(MechanismKind.LIFT, lift, one.motor(), one.motorName(), one.direction()),
                        LiftValue.values(),
                        value -> one.value(value)));
            } else if (mechanism instanceof Rig.RollerMechanism roller) {
                Roller one = roller.roller();
                Map<String, String> texts = named(MechanismKind.ROLLER, roller);
                texts.put(MOTOR, one.motor().label());
                texts.put(MOTOR_NAME, one.motorName().name());
                texts.put(DIRECTION, one.direction().asked());
                entries.add(entry(texts, RollerValue.values(), value -> one.value(value)));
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
            }
        }
        return entries;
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
                                })
                                .fold(Checked::ok, rule -> Checked.rejected(which + rule)),
                        rule -> Checked.rejected("mechanism " + number + ": " + rule));
    }

    private static Checked<Rig.Mechanism> arm(Entry entry) {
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
                                        .then(motorName -> Arm.of(motor, values, motorName, direction)))
                                .then(arm ->
                                        switches(entry).map(switches -> new Rig.ArmMechanism(name, arm, switches)))));
    }

    private static Checked<Rig.Mechanism> lift(Entry entry) {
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
                                        .then(motorName -> Lift.of(motor, values, motorName, direction)))
                                .then(lift ->
                                        switches(entry).map(switches -> new Rig.LiftMechanism(name, lift, switches)))));
    }

    private static Checked<Rig.Mechanism> roller(Entry entry) {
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
                                        .then(motorName -> Roller.of(motor, values, motorName, direction))))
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

    private static List<Rig.Mechanism> appended(List<Rig.Mechanism> before, Rig.Mechanism one) {
        List<Rig.Mechanism> after = new ArrayList<>(before);
        after.add(one);
        return after;
    }
}
