package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public final class RigFile {
    public static final int FORMAT = 1;
    public static final String KIND = "kind";
    public static final String NAME = "name";
    public static final String ARM = "arm";
    public static final String MOTOR = "motor";
    public static final String MOTOR_NAME = "motor_name";
    public static final String DIRECTION = "direction";

    public record Entry(Map<String, String> texts, Map<String, Double> numbers) {}

    private RigFile() {}

    public static List<String> kinds() {
        return List.of(ARM);
    }

    public static List<String> armTexts() {
        return List.of(KIND, NAME, MOTOR, MOTOR_NAME, DIRECTION);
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
                entries.add(armEntry(arm));
            }
        }
        return entries;
    }

    private static Entry armEntry(Rig.ArmMechanism mechanism) {
        Arm arm = mechanism.arm();
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put(KIND, ARM);
        texts.put(NAME, mechanism.name().name());
        texts.put(MOTOR, arm.motor().label());
        texts.put(MOTOR_NAME, arm.motorName().name());
        texts.put(DIRECTION, arm.direction().asked());
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (ArmValue value : ArmValue.values()) {
            numbers.put(value.asked(), arm.value(value));
        }
        return new Entry(texts, numbers);
    }

    private static Checked<Rig.Mechanism> mechanism(int number, Entry entry) {
        String kind = entry.texts().get(KIND);
        if (kind == null) {
            return Checked.rejected("mechanism " + number + ": a mechanism has a " + KIND);
        }
        if (!kinds().contains(kind)) {
            return Checked.rejected("mechanism " + number + ": a mechanism's kind is " + String.join(", ", kinds())
                    + ", not '" + kind + "'");
        }
        String name = entry.texts().get(NAME);
        String which = "mechanism " + number + (name == null ? "" : " (" + name + ")") + ": ";
        return arm(entry).fold(Checked::ok, rule -> Checked.rejected(which + rule));
    }

    private static Checked<Rig.Mechanism> arm(Entry entry) {
        List<String> numbers = new ArrayList<>();
        for (ArmValue value : ArmValue.values()) {
            numbers.add(value.asked());
        }
        Checked<Entry> whole = whole("an arm", entry, armTexts(), numbers);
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
                        .then(motor -> ArmDirection.named(entry.texts().getOrDefault(DIRECTION, text))
                                .then(direction -> DeviceName.of(entry.texts().getOrDefault(MOTOR_NAME, text))
                                        .then(motorName -> Arm.of(motor, values, motorName, direction)))
                                .map(arm -> new Rig.ArmMechanism(name, arm))));
    }

    private static Checked<Entry> whole(String a, Entry entry, List<String> texts, List<String> numbers) {
        Set<String> given = new LinkedHashSet<>(entry.texts().keySet());
        given.addAll(entry.numbers().keySet());
        for (String key : given) {
            if (!texts.contains(key) && !numbers.contains(key)) {
                return Checked.rejected(a + " has no " + key);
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
