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
        assertEquals(2, RigFile.FORMAT);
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
                "this rig is in format 3, newer than the 2 this simulator reads: pull develop",
                rejection(RigFile.read(3, List.of(anArm()))));
        assertEquals("a rig's format is a whole number from 1, not 0.5", rejection(RigFile.read(0.5, List.of())));
        assertEquals(
                "a rig's format is a whole number from 1, not NaN", rejection(RigFile.read(Double.NaN, List.of())));
    }

    @Test
    public void aMechanismOfAKindNoRigHasIsRefusedNamingTheKinds() {
        assertEquals(
                "mechanism 1: a mechanism's kind is arm, lift, not 'trebuchet'",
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
}
