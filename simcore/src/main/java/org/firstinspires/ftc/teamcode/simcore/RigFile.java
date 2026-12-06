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
    public static final int FORMAT = 2;
    public static final int ARMS_ONLY_FORMAT = 1;
    public static final String KIND = "kind";
    public static final String NAME = "name";
    public static final String MOTOR = "motor";
    public static final String MOTOR_NAME = "motor_name";
    public static final String DIRECTION = "direction";
    public static final String LOWER_SWITCH = "lower_switch";
    public static final String UPPER_SWITCH = "upper_switch";

    public record Entry(Map<String, String> texts, Map<String, Double> numbers) {}

    private RigFile() {}

    public static List<String> motorizedTexts() {
        return List.of(KIND, NAME, MOTOR, MOTOR_NAME, DIRECTION);
    }

    public static List<String> switchTexts() {
        return List.of(LOWER_SWITCH, UPPER_SWITCH);
    }

    public static int formatOf(Rig rig) {
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (!(mechanism instanceof Rig.ArmMechanism)
                    || !mechanism.switches().each().isEmpty()) {
                return FORMAT;
            }
        }
        return ARMS_ONLY_FORMAT;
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
                        MechanismKind.ARM,
                        arm,
                        one.motor(),
                        one.motorName(),
                        one.direction(),
                        ArmValue.values(),
                        value -> one.value(value)));
            } else if (mechanism instanceof Rig.LiftMechanism lift) {
                Lift one = lift.lift();
                entries.add(entry(
                        MechanismKind.LIFT,
                        lift,
                        one.motor(),
                        one.motorName(),
                        one.direction(),
                        LiftValue.values(),
                        value -> one.value(value)));
            }
        }
        return entries;
    }

    private static <V extends MechanismValue> Entry entry(
            MechanismKind kind,
            Rig.Mechanism mechanism,
            RevMotor motor,
            DeviceName motorName,
            RaiseDirection direction,
            V[] values,
            ToDoubleFunction<V> valueOf) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put(KIND, kind.asked());
        texts.put(NAME, mechanism.name().name());
        texts.put(MOTOR, motor.label());
        texts.put(MOTOR_NAME, motorName.name());
        texts.put(DIRECTION, direction.asked());
        mechanism.switches().lower().ifPresent(name -> texts.put(LOWER_SWITCH, name.name()));
        mechanism.switches().upper().ifPresent(name -> texts.put(UPPER_SWITCH, name.name()));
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
                                })
                                .fold(Checked::ok, rule -> Checked.rejected(which + rule)),
                        rule -> Checked.rejected("mechanism " + number + ": " + rule));
    }

    private static Checked<Rig.Mechanism> arm(Entry entry) {
        Checked<Entry> whole = whole("an arm", entry, ArmValue.values());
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
        Checked<Entry> whole = whole("a lift", entry, LiftValue.values());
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

    private static Checked<Entry> whole(String a, Entry entry, MechanismValue[] values) {
        List<String> texts = motorizedTexts();
        List<String> optional = switchTexts();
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
