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
    public static final int FORMAT = 3;
    public static final int WITHOUT_A_DRIVETRAIN_FORMAT = 2;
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

    public static List<String> drivetrainTexts(DriveLayout layout) {
        List<String> texts = new ArrayList<>(List.of(KIND, NAME, MOTOR));
        for (DriveSlot slot : layout.needed()) {
            texts.add(slot.asked());
            texts.add(slot.directionAsked());
        }
        return texts;
    }

    public static List<List<String>> drivetrainGroups(DriveLayout layout) {
        List<List<String>> groups = new ArrayList<>();
        for (DriveSlot slot : layout.optional()) {
            groups.add(List.of(slot.asked(), slot.directionAsked()));
        }
        groups.add(List.of(RigImu.NAME, RigImu.LOGO, RigImu.USB));
        for (DeadWheelPlace place : DeadWheelPlace.values()) {
            groups.add(List.of(
                    place.key(DeadWheelPlace.PORT),
                    place.key(DeadWheelPlace.DIRECTION),
                    DeadWheelValue.inPerTick(place).asked(),
                    DeadWheelValue.offset(place).asked()));
        }
        return groups;
    }

    public static int formatOf(Rig rig) {
        int format = ARMS_ONLY_FORMAT;
        for (Rig.Mechanism mechanism : rig.mechanisms()) {
            if (mechanism instanceof Rig.DrivetrainMechanism) {
                return FORMAT;
            }
            if (!(mechanism instanceof Rig.ArmMechanism)
                    || !mechanism.switches().each().isEmpty()) {
                format = WITHOUT_A_DRIVETRAIN_FORMAT;
            }
        }
        return format;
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
            } else if (mechanism instanceof Rig.DrivetrainMechanism drivetrain) {
                entries.add(entry(drivetrain));
            }
        }
        return entries;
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
                                    case MECANUM -> drivetrain(DriveLayout.MECANUM, entry);
                                    case TANK -> drivetrain(DriveLayout.TANK, entry);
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

    private static Checked<Rig.Mechanism> drivetrain(DriveLayout layout, Entry entry) {
        String a = "a " + layout.kind().label().toLowerCase(Locale.ROOT);
        List<String> texts = drivetrainTexts(layout);
        List<String> numbers = new ArrayList<>();
        for (DriveValue value : DriveValue.values()) {
            numbers.add(value.asked());
        }
        List<String> optionalTexts = new ArrayList<>();
        List<String> optionalNumbers = new ArrayList<>();
        for (List<String> group : drivetrainGroups(layout)) {
            for (String key : group) {
                if (key.endsWith("_in_per_tick") || key.endsWith("_offset_m")) {
                    optionalNumbers.add(key);
                } else {
                    optionalTexts.add(key);
                }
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
                                rolling -> RigDrivetrain.of(layout, motor, values, driven, sensed, rolling)))))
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

    private static <T> List<T> appended(List<T> before, T one) {
        List<T> after = new ArrayList<>(before);
        after.add(one);
        return after;
    }
}
