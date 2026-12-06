package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.Test;

public class RigFileTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static RigFile.Entry anArm(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "arm");
        texts.put("name", "arm");
        texts.put("motor", "REV HD Hex (bare)");
        texts.put("motor_name", "arm");
        texts.put("direction", "raises");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("gear_ratio", 60.0);
        numbers.put("mass_kg", 0.5);
        numbers.put("pivot_to_mass_m", 0.2);
        numbers.put("lower_stop_deg", -30.0);
        numbers.put("upper_stop_deg", 90.0);
        numbers.put("start_deg", -30.0);
        for (int i = 0; i < changed.length; i += 2) {
            String key = (String) changed[i];
            Object value = changed[i + 1];
            texts.remove(key);
            numbers.remove(key);
            if (value instanceof String text) {
                texts.put(key, text);
            } else if (value instanceof Number number) {
                numbers.put(key, number.doubleValue());
            }
        }
        return new RigFile.Entry(texts, numbers);
    }

    private static RigFile.Entry aLift(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "lift");
        texts.put("name", "lift");
        texts.put("motor", "REV HD Hex (bare)");
        texts.put("motor_name", "lift");
        texts.put("direction", "raises");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("gear_ratio", 20.0);
        numbers.put("spool_diameter_m", 0.04);
        numbers.put("mass_kg", 1.0);
        numbers.put("lower_stop_m", 0.0);
        numbers.put("upper_stop_m", 0.6);
        numbers.put("start_m", 0.0);
        for (int i = 0; i < changed.length; i += 2) {
            String key = (String) changed[i];
            Object value = changed[i + 1];
            texts.remove(key);
            numbers.remove(key);
            if (value instanceof String text) {
                texts.put(key, text);
            } else if (value instanceof Number number) {
                numbers.put(key, number.doubleValue());
            }
        }
        return new RigFile.Entry(texts, numbers);
    }

    private static RigFile.Entry aMecanum(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "mecanum");
        texts.put("name", "drivetrain");
        texts.put("motor", "REV HD Hex (bare)");
        texts.put("left_front", "leftFront");
        texts.put("left_front_direction", "drives_backward");
        texts.put("right_front", "rightFront");
        texts.put("right_front_direction", "drives_backward");
        texts.put("left_back", "leftBack");
        texts.put("left_back_direction", "drives_forward");
        texts.put("right_back", "rightBack");
        texts.put("right_back_direction", "drives_forward");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("gear_ratio", 20.0);
        numbers.put("wheel_diameter_m", 0.075);
        numbers.put("mass_kg", 15.0);
        numbers.put("track_width_m", 0.35);
        numbers.put("wheelbase_m", 0.3);
        numbers.put("traction_m_s2", 8.0);
        return entry(texts, numbers, changed);
    }

    private static RigFile.Entry aTank(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "tank");
        texts.put("name", "drivetrain");
        texts.put("motor", "REV HD Hex (bare)");
        texts.put("left", "left");
        texts.put("left_direction", "drives_backward");
        texts.put("right", "right");
        texts.put("right_direction", "drives_forward");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("gear_ratio", 20.0);
        numbers.put("wheel_diameter_m", 0.075);
        numbers.put("mass_kg", 15.0);
        numbers.put("track_width_m", 0.35);
        numbers.put("wheelbase_m", 0.3);
        numbers.put("traction_m_s2", 8.0);
        return entry(texts, numbers, changed);
    }

    private static RigFile.Entry entry(Map<String, String> texts, Map<String, Double> numbers, Object... changed) {
        for (int i = 0; i < changed.length; i += 2) {
            String key = (String) changed[i];
            Object value = changed[i + 1];
            texts.remove(key);
            numbers.remove(key);
            if (value instanceof String text) {
                texts.put(key, text);
            } else if (value instanceof Number number) {
                numbers.put(key, number.doubleValue());
            }
        }
        return new RigFile.Entry(texts, numbers);
    }

    private static RigFile.Entry aRoller(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "roller");
        texts.put("name", "roller");
        texts.put("motor", "REV HD Hex (bare)");
        texts.put("motor_name", "roller");
        texts.put("direction", "counterclockwise");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("gear_ratio", 5.0);
        numbers.put("mass_kg", 0.5);
        numbers.put("radius_m", 0.05);
        return entry(texts, numbers, changed);
    }

    private static RigFile.Entry aServo(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "servo");
        texts.put("name", "wrist");
        texts.put("servo_name", "wrist");
        texts.put("direction", "counterclockwise");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("slew_s_per_60deg", 0.168);
        numbers.put("start_deg", 0.0);
        return entry(texts, numbers, changed);
    }

    private static RigFile.Entry aContinuousServo(Object... changed) {
        Map<String, String> texts = new LinkedHashMap<>();
        texts.put("kind", "continuous_servo");
        texts.put("name", "spinner");
        texts.put("servo_name", "spinner");
        texts.put("direction", "counterclockwise");
        Map<String, Double> numbers = new LinkedHashMap<>();
        numbers.put("full_speed_rpm", 60.0);
        return entry(texts, numbers, changed);
    }

    @Test
    public void aRollerAServoAndAContinuousServoAreReadAndWrittenBackInTheThirdFormat() {
        List<RigFile.Entry> entries = List.of(
                aRoller("gear_ratio", 3, "direction", "clockwise"),
                aServo("start_deg", -45, "slew_s_per_60deg", 0.2),
                aContinuousServo("full_speed_rpm", 100));

        Rig rig = Valid.value(RigFile.read(3, entries));

        Rig.RollerMechanism roller = (Rig.RollerMechanism) rig.mechanisms().get(0);
        assertEquals(3, roller.roller().value(RollerValue.GEAR_RATIO), 0);
        assertEquals(TurnDirection.CLOCKWISE, roller.roller().direction());
        Rig.ServoMechanism servo = (Rig.ServoMechanism) rig.mechanisms().get(1);
        assertEquals("wrist", servo.servo().servoName().name());
        assertEquals(-45, servo.servo().value(PositionServoValue.START), 0);
        Rig.ContinuousServoMechanism spinner =
                (Rig.ContinuousServoMechanism) rig.mechanisms().get(2);
        assertEquals(100, spinner.servo().value(ContinuousServoValue.FULL_SPEED), 0);
        assertEquals(entries, RigFile.entries(rig));
        assertEquals(3, RigFile.formatOf(rig));
        assertEquals(3, RigFile.formatOf(Valid.value(RigFile.read(3, List.of(aServo())))));
        assertEquals(2, RigFile.formatOf(Valid.value(RigFile.read(3, List.of(aLift())))));
    }

    @Test
    public void aServoHasNoMotorAndNoLimitSwitchAndARollerNoLimitSwitch() {
        assertEquals(
                "mechanism 1 (wrist): a servo has no motor",
                rejection(RigFile.read(3, List.of(aServo("motor", "REV Core Hex")))));
        assertEquals(
                "mechanism 1 (wrist): a servo has a servo_name",
                rejection(RigFile.read(3, List.of(aServo("servo_name", null)))));
        assertEquals(
                "mechanism 1 (roller): a roller has no lower_switch",
                rejection(RigFile.read(3, List.of(aRoller("lower_switch", "rollerDown")))));
        assertEquals(
                "mechanism 1 (spinner): a direction is counterclockwise or clockwise, not 'raises'",
                rejection(RigFile.read(3, List.of(aContinuousServo("direction", "raises")))));
        assertEquals(
                "two devices are named 'wrist', in wrist and in spinner",
                rejection(RigFile.read(3, List.of(aServo(), aContinuousServo("servo_name", "wrist")))));
    }

    @Test
    public void aMecanumWithAnImuAndBothDeadWheelsIsReadAndWrittenBackInTheSixthFormat() {
        RigFile.Entry entry = aMecanum(
                "imu",
                "imu",
                "imu_logo",
                "RIGHT",
                "imu_usb",
                "UP",
                "parallel_port",
                "rightBack",
                "parallel_direction",
                "counts_down",
                "parallel_in_per_tick",
                0.0005,
                "parallel_offset_m",
                -0.01,
                "perpendicular_port",
                "leftFront",
                "perpendicular_direction",
                "counts_up",
                "perpendicular_in_per_tick",
                0.0006,
                "perpendicular_offset_m",
                -0.09);

        Rig rig = Valid.value(RigFile.read(6, List.of(entry)));

        RigDrivetrain drivetrain = ((Rig.DrivetrainMechanism) rig.mechanisms().get(0)).drivetrain();
        assertEquals(DriveLayout.MECANUM, drivetrain.layout());
        assertEquals(
                Optional.of(new RigImu(
                        Valid.value(DeviceName.of("imu")), Valid.value(HubMounting.of(Facing.RIGHT, Facing.UP)))),
                drivetrain.imu());
        assertEquals(
                Optional.of(Valid.value(RigDeadWheel.of(
                        DeadWheelPlace.PERPENDICULAR,
                        Valid.value(DeviceName.of("leftFront")),
                        0.0006,
                        -0.09,
                        DeadWheelCount.COUNTS_UP))),
                drivetrain.deadWheel(DeadWheelPlace.PERPENDICULAR));
        assertEquals(6, RigFile.formatOf(rig));
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
        assertEquals(
                new java.util.HashSet<>(entry.texts().entrySet()),
                new java.util.HashSet<>(RigFile.entries(rig).get(0).texts().entrySet()));
        assertEquals(entry.numbers(), RigFile.entries(rig).get(0).numbers());
    }

    @Test
    public void aTankWithASecondMotorOnEachSideIsReadAndWrittenBack() {
        RigFile.Entry entry = aTank(
                "left_second",
                "left2",
                "left_second_direction",
                "drives_backward",
                "right_second",
                "right2",
                "right_second_direction",
                "drives_forward");

        Rig rig = Valid.value(RigFile.read(6, List.of(entry)));

        assertEquals(
                4,
                ((Rig.DrivetrainMechanism) rig.mechanisms().get(0))
                        .drivetrain()
                        .motors()
                        .size());
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
    }

    @Test
    public void aDrivetrainsSensorOrSecondMotorIsGivenWholeOrNotAtAll() {
        assertEquals(
                "mechanism 1 (drivetrain): a tank drivetrain has a left_second_direction with its left_second",
                rejection(RigFile.read(6, List.of(aTank("left_second", "left2")))));
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain has a imu_usb with its imu",
                rejection(RigFile.read(6, List.of(aMecanum("imu", "imu", "imu_logo", "RIGHT")))));
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain has a parallel_direction with its parallel_port",
                rejection(RigFile.read(
                        5,
                        List.of(aMecanum(
                                "parallel_port",
                                "rightBack",
                                "parallel_in_per_tick",
                                0.0005,
                                "parallel_offset_m",
                                0)))));
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain has no left_second",
                rejection(RigFile.read(6, List.of(aMecanum("left_second", "left2")))));
    }

    @Test
    public void aDrivetrainsValuesAreCheckedAsItIsRead() {
        assertEquals(
                "mechanism 1 (drivetrain): left_front_direction: a wheel's direction is drives_forward or"
                        + " drives_backward, not 'up'",
                rejection(RigFile.read(6, List.of(aMecanum("left_front_direction", "up")))));
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain has a traction_m_s2",
                rejection(RigFile.read(6, List.of(aMecanum("traction_m_s2", null)))));
        assertEquals(
                "mechanism 1 (drivetrain): the hub's logo and its USB ports face along different axes, not UP and"
                        + " DOWN, not LEFT and RIGHT, not FORWARD and BACKWARD: the logo faces UP and the USB ports DOWN",
                rejection(RigFile.read(6, List.of(aMecanum("imu", "imu", "imu_logo", "UP", "imu_usb", "DOWN")))));
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain's gear_ratio is a number, not 'twenty'",
                rejection(RigFile.read(6, List.of(aMecanum("gear_ratio", "twenty")))));
    }

    @Test
    public void aRigWithTwoDrivetrainsIsRefusedNamingTheRule() {
        assertEquals(
                "a rig holds one drivetrain at most, not two: drivetrain and tank",
                rejection(RigFile.read(
                        5, List.of(aMecanum(), aTank("name", "tank", "left", "tankLeft", "right", "tankRight")))));
    }

    @Test
    public void aLiftWithALimitSwitchAtItsLowerStopIsReadAndWrittenBack() {
        Rig rig = Valid.value(RigFile.read(2, List.of(aLift("spool_diameter_m", 0.03, "lower_switch", "liftDown"))));

        Rig.LiftMechanism lift = (Rig.LiftMechanism) rig.mechanisms().get(0);
        assertEquals("lift", lift.name().name());
        assertEquals(0.03, lift.lift().value(LiftValue.SPOOL_DIAMETER), 0);
        assertEquals(
                Optional.of(Valid.value(DeviceName.of("liftDown"))),
                lift.switches().lower());
        assertEquals(Optional.empty(), lift.switches().upper());
        assertEquals(List.of(aLift("spool_diameter_m", 0.03, "lower_switch", "liftDown")), RigFile.entries(rig));
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
    }

    @Test
    public void anArmMayHaveALimitSwitchAtEitherStop() {
        Rig rig = Valid.value(RigFile.read(2, List.of(anArm("upper_switch", "armUp", "lower_switch", "armDown"))));

        Rig.ArmMechanism arm = (Rig.ArmMechanism) rig.mechanisms().get(0);
        assertEquals(
                Optional.of(Valid.value(DeviceName.of("armDown"))),
                arm.switches().lower());
        assertEquals(
                Optional.of(Valid.value(DeviceName.of("armUp"))), arm.switches().upper());
    }

    @Test
    public void aRigOfArmsWithoutSwitchesIsWrittenInTheFirstFormatSoASimulatorFromBeforeLiftsStillReadsIt() {
        assertEquals(7, RigFile.FORMAT);
        assertEquals(1, RigFile.formatOf(Valid.value(RigFile.read(2, List.of(anArm())))));
        assertEquals(2, RigFile.formatOf(Valid.value(RigFile.read(2, List.of(anArm("lower_switch", "armDown"))))));
        assertEquals(2, RigFile.formatOf(Valid.value(RigFile.read(2, List.of(anArm(), aLift())))));
    }

    @Test
    public void aSwitchIsNamedAsAnyDeviceIsAndNoDeviceInARigSharesItsName() {
        assertEquals(
                "mechanism 1 (lift): lower_switch: a device's name is not blank, not ''",
                rejection(RigFile.read(2, List.of(aLift("lower_switch", "")))));
        assertEquals(
                "two devices are named 'lift', in lift and in lift",
                rejection(RigFile.read(2, List.of(aLift("upper_switch", "lift")))));
        assertEquals(
                "mechanism 1 (lift): a lift's lower_switch is text, not 1.0",
                rejection(RigFile.read(2, List.of(aLift("lower_switch", 1)))));
    }

    @Test
    public void aLiftMissingAValueOrGivenAnArmsIsRefusedNamingIt() {
        assertEquals(
                "mechanism 1 (lift): a lift has a spool_diameter_m",
                rejection(RigFile.read(2, List.of(aLift("spool_diameter_m", null)))));
        assertEquals(
                "mechanism 1 (lift): a lift has no pivot_to_mass_m",
                rejection(RigFile.read(2, List.of(aLift("pivot_to_mass_m", 0.2)))));
        assertEquals(
                "mechanism 1 (lift): a lift starts between its stops, 0.0 to 0.6 m, not at 0.9 m",
                rejection(RigFile.read(2, List.of(aLift("start_m", 0.9)))));
    }

    @Test
    public void aFileInTheFormatThisSimulatorWritesIsReadAsTheRigItHolds() {
        Rig rig = Valid.value(RigFile.read(1, List.of(anArm("gear_ratio", 40, "motor", "REV Core Hex"))));

        Rig.ArmMechanism arm = (Rig.ArmMechanism) rig.mechanisms().get(0);
        assertEquals("arm", arm.name().name());
        assertEquals(RevMotor.CORE_HEX, arm.arm().motor());
        assertEquals(40, arm.arm().value(ArmValue.GEAR_RATIO), 0);
        assertEquals(RaiseDirection.RAISES, arm.arm().direction());
        assertEquals("arm", arm.arm().motorName().name());
    }

    @Test
    public void aRigWrittenAndReadBackIsTheSameRig() {
        Rig rig = Valid.value(RigFile.read(1, List.of(anArm("direction", "lowers", "start_deg", 10))));

        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
        assertEquals(List.of(anArm("direction", "lowers", "start_deg", 10)), RigFile.entries(rig));
    }

    @Test
    public void aFileStampedWithAFormatNewerThanAnyThisSimulatorReadsIsRefusedNamingTheVersion() {
        assertEquals(
                "this rig is in format 8, newer than the 7 this simulator reads: pull develop",
                rejection(RigFile.read(8, List.of(anArm()))));
        assertEquals("a rig's format is a whole number from 1, not 0.5", rejection(RigFile.read(0.5, List.of())));
        assertEquals(
                "a rig's format is a whole number from 1, not NaN", rejection(RigFile.read(Double.NaN, List.of())));
    }

    @Test
    public void aMechanismOfAKindNoRigHasIsRefusedNamingTheKinds() {
        assertEquals(
                "mechanism 1: a mechanism's kind is arm, lift, roller, servo, continuous_servo, mecanum, tank, not"
                        + " 'trebuchet'",
                rejection(RigFile.read(1, List.of(anArm("kind", "trebuchet")))));
    }

    @Test
    public void aMechanismMissingAValueIsRefusedNamingIt() {
        assertEquals(
                "mechanism 1 (arm): an arm has a gear_ratio",
                rejection(RigFile.read(1, List.of(anArm("gear_ratio", null)))));
        assertEquals("mechanism 1: a mechanism has a kind", rejection(RigFile.read(1, List.of(anArm("kind", null)))));
    }

    @Test
    public void aMechanismWithAValueItsKindDoesNotHaveIsRefusedNamingIt() {
        assertEquals(
                "mechanism 1 (arm): an arm has no spool_diameter_m",
                rejection(RigFile.read(1, List.of(anArm("spool_diameter_m", 0.03)))));
    }

    @Test
    public void aValueGivenAsTheWrongKindOfThingIsRefusedNamingIt() {
        assertEquals(
                "mechanism 1 (arm): an arm's gear_ratio is a number, not 'sixty'",
                rejection(RigFile.read(1, List.of(anArm("gear_ratio", "sixty")))));
        assertEquals(
                "mechanism 1 (arm): an arm's motor is text, not 3.0",
                rejection(RigFile.read(1, List.of(anArm("motor", 3)))));
    }

    @Test
    public void aMechanismsRuleBrokenIsRefusedNamingTheMechanismAndTheRule() {
        assertEquals(
                "mechanism 2 (wrist): Gear ratio is from 1.0 to 1000.0 :1, not 0.0",
                rejection(RigFile.read(
                        1, List.of(anArm(), anArm("name", "wrist", "motor_name", "wrist", "gear_ratio", 0)))));
        assertEquals(
                "mechanism 1 (arm): a motor is REV HD Hex (bare) or REV Core Hex, not 'NeveRest 40'",
                rejection(RigFile.read(1, List.of(anArm("motor", "NeveRest 40")))));
        assertEquals(
                "mechanism 1 (arm): a direction is raises or lowers, not 'up'",
                rejection(RigFile.read(1, List.of(anArm("direction", "up")))));
        assertEquals(
                "mechanism 1 (arm): a device's name is not blank, not ''",
                rejection(RigFile.read(1, List.of(anArm("motor_name", "")))));
    }

    @Test
    public void aRigsOwnRuleBrokenIsRefusedNamingIt() {
        assertEquals(
                "two mechanisms are named 'arm'",
                rejection(RigFile.read(1, List.of(anArm(), anArm("motor_name", "wrist")))));
    }

    private static RigFile.Entry conditions(Object... given) {
        Map<String, String> texts = new LinkedHashMap<>();
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (int i = 0; i < given.length; i += 2) {
            if (given[i + 1] instanceof String text) {
                texts.put((String) given[i], text);
            } else if (given[i + 1] instanceof Number number) {
                numbers.put((String) given[i], number.doubleValue());
            }
        }
        return new RigFile.Entry(texts, numbers);
    }

    @Test
    public void aRigsConditionsAreReadWithAnyNotGivenAsBuiltAndWrittenBackWhole() {
        Rig rig = Valid.value(RigFile.read(
                4,
                conditions("resistance_ohm", 0.25, "freshest_v", 13, "voltage_sensor", "battery"),
                List.of(anArm())));

        assertEquals(0.25, rig.conditions().value(RigCondition.RESISTANCE_OHMS), 0);
        assertEquals(13, rig.conditions().value(RigCondition.FRESHEST_VOLTS), 0);
        assertEquals(12, rig.conditions().value(RigCondition.FLATTEST_VOLTS), 0);
        assertEquals("battery", rig.conditions().voltageSensor().name());
        RigFile.Entry written = RigFile.conditions(rig).orElseThrow();
        assertEquals("battery", written.texts().get("voltage_sensor"));
        assertEquals(0.25, written.numbers().get("resistance_ohm"), 0);
        assertEquals(0.02, written.numbers().get("loop_s"), 0);
        assertEquals(11, written.numbers().size());
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, written, RigFile.entries(rig))));
    }

    @Test
    public void aRigWhoseConditionsAreAsBuiltWritesNoneAndStaysInTheFormatItsMechanismsNeed() {
        Rig rig = Valid.value(RigFile.read(4, conditions("resistance_ohm", 0.1), List.of(anArm())));
        Rig sagging = Valid.value(RigFile.read(4, conditions("resistance_ohm", 0.3), List.of(anArm())));

        assertEquals(Optional.empty(), RigFile.conditions(rig));
        assertEquals(1, RigFile.formatOf(rig));
        assertEquals(4, RigFile.formatOf(sagging));
        assertEquals(
                RigConditions.defaults(),
                Valid.value(RigFile.read(1, List.of(anArm()))).conditions());
    }

    @Test
    public void everyConditionIsSetOutForARigAsBuiltToo() {
        Rig rig = Valid.value(RigFile.read(1, List.of(anArm())));

        RigFile.Entry all = RigFile.everyCondition(rig);

        assertEquals("Control Hub", all.texts().get("voltage_sensor"));
        assertEquals(13.8, all.numbers().get("freshest_v"), 0);
        assertEquals(0.1, all.numbers().get("spread"), 0);
        assertEquals(11, all.numbers().size());
    }

    @Test
    public void aRigWithADrivetrainAndChangedConditionsIsInTheDrivetrainsFormat() {
        Rig sagging = Valid.value(RigFile.read(6, conditions("resistance_ohm", 0.3), List.of(aMecanum())));

        assertEquals(6, RigFile.formatOf(sagging));
    }

    @Test
    public void aConditionBrokenOrUnknownIsRefusedNamingIt() {
        assertEquals(
                "conditions: Flattest battery may not be more than freshest battery, not 13.0 V against 12.5 V",
                rejection(RigFile.read(4, conditions("flattest_v", 13, "freshest_v", 12.5), List.of())));
        assertEquals(
                "conditions: a rig's conditions have no gravity",
                rejection(RigFile.read(4, conditions("gravity", 9.8), List.of())));
        assertEquals(
                "conditions: a rig's voltage_sensor is text, not 3.0",
                rejection(RigFile.read(4, conditions("voltage_sensor", 3), List.of())));
        assertEquals(
                "conditions: a rig's loop_s is a number, not 'fast'",
                rejection(RigFile.read(4, conditions("loop_s", "fast"), List.of())));
    }

    @Test
    public void theVoltageSensorSharesItsNameWithNoOtherDevice() {
        assertEquals(
                "two devices are named 'arm', in arm and in the rig's voltage sensor",
                rejection(RigFile.read(4, conditions("voltage_sensor", "arm"), List.of(anArm()))));
    }

    @Test
    public void aFittedMechanismIsWrittenInTheFifthFormatSayingItRunsOnFittedValuesAndReadBack() {
        Rig rig = Valid.value(RigFile.read(
                5,
                List.of(aRoller(
                        "runs_on",
                        "fitted",
                        "ks_volts",
                        2.69,
                        "kv_volt_seconds_per_tick",
                        0.004084,
                        "ka_volt_seconds_squared_per_tick",
                        0.00386))));

        RigFile.Entry written = RigFile.entries(rig).get(0);

        assertEquals(5, RigFile.formatOf(rig));
        assertEquals("fitted", written.texts().get("runs_on"));
        assertEquals(2.69, written.numbers().get("ks_volts"), 0);
        assertEquals(0.004084, written.numbers().get("kv_volt_seconds_per_tick"), 0);
        assertEquals(0.00386, written.numbers().get("ka_volt_seconds_squared_per_tick"), 0);
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
        Rig.RollerMechanism roller = (Rig.RollerMechanism) rig.mechanisms().get(0);
        assertEquals("fitted", roller.roller().runsOn().asked());
    }

    @Test
    public void aMechanismPutBackOnPhysicalValuesWritesNoFittedValuesAndTheRigFallsBackToTheFormatItNeeds() {
        Rig fitted = Valid.value(RigFile.read(
                5,
                List.of(anArm(
                        "runs_on",
                        "fitted",
                        "ks_volts",
                        0.5,
                        "kv_volt_seconds_per_tick",
                        0.004,
                        "ka_volt_seconds_squared_per_tick",
                        0.0001))));
        Rig.ArmMechanism arm = (Rig.ArmMechanism) fitted.mechanisms().get(0);
        Rig physical = Valid.value(Rig.of(
                List.of(new Rig.ArmMechanism(arm.name(), arm.arm().runningOn(RunsOn.physical()), arm.switches()))));

        RigFile.Entry written = RigFile.entries(physical).get(0);

        assertEquals(1, RigFile.formatOf(physical));
        assertEquals(null, written.texts().get("runs_on"));
        assertEquals(null, written.numbers().get("kv_volt_seconds_per_tick"));
        assertEquals(Valid.value(RigFile.read(1, List.of(anArm()))), physical);
    }

    @Test
    public void aFileFromBeforeFittedValuesReadsAsPhysicalAsDoesOneSayingSo() {
        Rig older = Valid.value(RigFile.read(4, List.of(anArm(), aLift(), aRoller())));
        Rig saying = Valid.value(RigFile.read(5, List.of(aRoller("runs_on", "physical"))));

        for (Rig.Mechanism mechanism : older.mechanisms()) {
            RunsOn runsOn = Valid.value(RunsOn.fitted(Map.of()));
            if (mechanism instanceof Rig.ArmMechanism arm) {
                runsOn = arm.arm().runsOn();
            } else if (mechanism instanceof Rig.LiftMechanism lift) {
                runsOn = lift.lift().runsOn();
            } else if (mechanism instanceof Rig.RollerMechanism roller) {
                runsOn = roller.roller().runsOn();
            }
            assertEquals(mechanism.name() + " runs on", RunsOn.physical(), runsOn);
        }
        assertEquals(Valid.value(RigFile.read(3, List.of(aRoller()))), saying);
    }

    @Test
    public void aFittedKvOutsideItsRangeIsRefusedNamingTheMechanismAndTheRule() {
        assertEquals(
                "mechanism 1 (roller): kV is from 4.0E-4 to 0.2 V s/tick, not 1.0",
                rejection(RigFile.read(
                        5,
                        List.of(aRoller(
                                "runs_on",
                                "fitted",
                                "ks_volts",
                                2.69,
                                "kv_volt_seconds_per_tick",
                                1,
                                "ka_volt_seconds_squared_per_tick",
                                0.00386)))));
    }

    @Test
    public void fittedValuesAreGivenWhollyAndOnlyForAMotorizedMechanismRunningOnThem() {
        assertEquals(
                "mechanism 1 (roller): a roller running on fitted values has a ka_volt_seconds_squared_per_tick",
                rejection(RigFile.read(
                        5,
                        List.of(aRoller(
                                "runs_on", "fitted", "ks_volts", 2.69, "kv_volt_seconds_per_tick", 0.004084)))));
        assertEquals(
                "mechanism 1 (arm): an arm running on physical values has no ks_volts",
                rejection(RigFile.read(5, List.of(anArm("ks_volts", 2.69)))));
        assertEquals(
                "mechanism 1 (lift): a mechanism runs on physical or fitted values, not 'guessed'",
                rejection(RigFile.read(5, List.of(aLift("runs_on", "guessed")))));
        assertEquals(
                "mechanism 1 (lift): a lift's runs_on is text, not 1.0",
                rejection(RigFile.read(5, List.of(aLift("runs_on", 1)))));
        assertEquals(
                "mechanism 1 (roller): a roller's kv_volt_seconds_per_tick is a number, not 'fast'",
                rejection(RigFile.read(
                        5,
                        List.of(aRoller(
                                "runs_on",
                                "fitted",
                                "ks_volts",
                                2.69,
                                "kv_volt_seconds_per_tick",
                                "fast",
                                "ka_volt_seconds_squared_per_tick",
                                0.00386)))));
        assertEquals(
                "mechanism 1 (wrist): a servo has no runs_on",
                rejection(RigFile.read(5, List.of(aServo("runs_on", "fitted")))));
    }

    @Test
    public void aFittedMecanumIsWrittenInTheSeventhFormatSayingItRunsOnFittedValuesAndReadBack() {
        Rig rig = Valid.value(RigFile.read(
                7,
                List.of(aMecanum(
                        "runs_on",
                        "fitted",
                        "ks_volts",
                        0.99,
                        "kv_volt_seconds_per_tick",
                        0.0057,
                        "ka_volt_seconds_squared_per_tick",
                        0.0022))));

        RigFile.Entry written = RigFile.entries(rig).get(0);

        assertEquals(7, RigFile.formatOf(rig));
        assertEquals("fitted", written.texts().get("runs_on"));
        assertEquals(0.99, written.numbers().get("ks_volts"), 0);
        assertEquals(0.0057, written.numbers().get("kv_volt_seconds_per_tick"), 0);
        assertEquals(0.0022, written.numbers().get("ka_volt_seconds_squared_per_tick"), 0);
        assertEquals(rig, Valid.value(RigFile.read(RigFile.FORMAT, RigFile.entries(rig))));
        Rig.DrivetrainMechanism drivetrain =
                (Rig.DrivetrainMechanism) rig.mechanisms().get(0);
        assertEquals("fitted", drivetrain.drivetrain().runsOn().asked());
    }

    @Test
    public void aDrivetrainFromBeforeFittedDrivetrainsReadsAsPhysicalAndOnePutBackOnThemStaysInTheSixthFormat() {
        Rig older = Valid.value(RigFile.read(6, List.of(aTank())));
        Rig fitted = Valid.value(RigFile.read(
                7,
                List.of(aTank(
                        "runs_on",
                        "fitted",
                        "ks_volts",
                        0.99,
                        "kv_volt_seconds_per_tick",
                        0.0057,
                        "ka_volt_seconds_squared_per_tick",
                        0.0022))));
        Rig.DrivetrainMechanism tank =
                (Rig.DrivetrainMechanism) fitted.mechanisms().get(0);
        Rig physical = Valid.value(Rig.of(List.of(
                new Rig.DrivetrainMechanism(tank.name(), tank.drivetrain().runningOn(RunsOn.physical())))));

        RigFile.Entry written = RigFile.entries(physical).get(0);

        assertEquals(
                RunsOn.physical(),
                ((Rig.DrivetrainMechanism) older.mechanisms().get(0))
                        .drivetrain()
                        .runsOn());
        assertEquals(6, RigFile.formatOf(physical));
        assertEquals(null, written.texts().get("runs_on"));
        assertEquals(null, written.numbers().get("ks_volts"));
        assertEquals(older, physical);
    }

    @Test
    public void aDrivetrainsFittedValuesAreGivenWhollyAndOnlyWhenItRunsOnThem() {
        assertEquals(
                "mechanism 1 (drivetrain): a mecanum drivetrain running on fitted values has a"
                        + " ka_volt_seconds_squared_per_tick",
                rejection(RigFile.read(
                        7,
                        List.of(aMecanum("runs_on", "fitted", "ks_volts", 0.99, "kv_volt_seconds_per_tick", 0.0057)))));
        assertEquals(
                "mechanism 1 (drivetrain): a tank drivetrain running on physical values has no ks_volts",
                rejection(RigFile.read(7, List.of(aTank("ks_volts", 0.99)))));
        assertEquals(
                "mechanism 1 (drivetrain): kS is from 0.0 to 12.0 V, not 13.0",
                rejection(RigFile.read(
                        7,
                        List.of(aMecanum(
                                "runs_on",
                                "fitted",
                                "ks_volts",
                                13,
                                "kv_volt_seconds_per_tick",
                                0.0057,
                                "ka_volt_seconds_squared_per_tick",
                                0.0022)))));
    }
}
