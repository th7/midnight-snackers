package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import java.util.List;
import java.util.Map;
import org.junit.Test;

public class RigTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Rig.Mechanism anArm(String name, String motorName) {
        return new Rig.ArmMechanism(
                Valid.value(MechanismName.of(name)),
                Valid.value(
                        Arm.of(RevMotor.HD_HEX, Map.of(), Valid.value(DeviceName.of(motorName)), ArmDirection.RAISES)));
    }

    @Test
    public void aRigMayHoldNoMechanismAtAll() {
        assertEquals(List.of(), Valid.value(Rig.of(List.of())).mechanisms());
    }

    @Test
    public void aRigHoldsItsMechanismsInTheOrderTheyWereAdded() {
        Rig rig = Valid.value(Rig.of(List.of(anArm("shoulder", "shoulder"), anArm("elbow", "elbow"))));

        assertEquals(List.of(anArm("shoulder", "shoulder"), anArm("elbow", "elbow")), rig.mechanisms());
    }

    @Test
    public void noTwoMechanismsInARigShareAName() {
        assertEquals(
                "two mechanisms are named 'arm'",
                rejection(Rig.of(List.of(anArm("arm", "left"), anArm("arm", "right")))));
    }

    @Test
    public void noTwoDevicesInARigShareAName() {
        assertEquals(
                "two devices are named 'arm', in shoulder and in elbow",
                rejection(Rig.of(List.of(anArm("shoulder", "arm"), anArm("elbow", "arm")))));
    }

    @Test
    public void aRigsDevicesAreEachMechanismsByNameAndKind() {
        Rig rig = Valid.value(Rig.of(List.of(anArm("shoulder", "lift motor"))));

        assertEquals(
                List.of(new Rig.Device(Valid.value(DeviceName.of("lift motor")), Rig.DeviceKind.MOTOR)), rig.devices());
    }

    @Test
    public void aMechanismIsNamedByAnyTextThatIsNotBlankAndHasNoSpaceAroundIt() {
        assertEquals("left arm", Valid.value(MechanismName.of("left arm")).name());
        assertEquals("a mechanism's name is not blank, not ''", rejection(MechanismName.of("")));
        assertEquals("a mechanism's name has no space around it, not ' arm'", rejection(MechanismName.of(" arm")));
    }

    @Test
    public void aRigIsNamedAsAFileCanBeOnEveryComputer() {
        assertEquals("arm-test_2", Valid.value(RigName.of("arm-test_2")).name());
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not ''",
                rejection(RigName.of("")));
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not '../x'",
                rejection(RigName.of("../x")));
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not '-arm'",
                rejection(RigName.of("-arm")));
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not 'arm test'",
                rejection(RigName.of("arm test")));
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not 'é'",
                rejection(RigName.of("é")));
        assertEquals("x".repeat(64), Valid.value(RigName.of("x".repeat(64))).name());
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not '"
                        + "x".repeat(65) + "'",
                rejection(RigName.of("x".repeat(65))));
    }

    @Test
    public void anArmAddedToARigIsTheDefaultArmNamedArmOrTheFirstNumberAfterItThatIsFree() {
        Rig empty = Valid.value(Rig.of(List.of()));

        Rig one = Valid.value(empty.adding(MechanismKind.ARM));
        assertEquals(List.of(anArm("arm", "arm")), one.mechanisms());
        Rig two = Valid.value(one.adding(MechanismKind.ARM));
        assertEquals(List.of(anArm("arm", "arm"), anArm("arm2", "arm2")), two.mechanisms());
        Rig taken = Valid.value(Rig.of(List.of(anArm("shoulder", "arm2"), anArm("arm", "elbow"))));
        assertEquals(
                anArm("arm3", "arm3"),
                Valid.value(taken.adding(MechanismKind.ARM)).mechanisms().get(2));
    }

    @Test
    public void eachKindIsNamedAsTheFileAndTheRigTabNameIt() {
        assertEquals("arm", MechanismKind.ARM.asked());
        assertEquals("Arm", MechanismKind.ARM.label());
        assertEquals(MechanismKind.ARM, Valid.value(MechanismKind.named("arm")));
        assertEquals("a mechanism's kind is arm, not 'trebuchet'", rejection(MechanismKind.named("trebuchet")));
    }
}
