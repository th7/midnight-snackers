package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.Test;

public class RigTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Rig.Mechanism anArm(String name, String motorName) {
        return new Rig.ArmMechanism(
                Valid.value(MechanismName.of(name)),
                Valid.value(Arm.of(
                        RevMotor.HD_HEX, Map.of(), Valid.value(DeviceName.of(motorName)), RaiseDirection.RAISES)));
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
    public void aLiftAddedToARigIsTheDefaultLiftNamedLiftOrTheFirstNumberAfterItThatIsFree() {
        Rig one = Valid.value(Valid.value(Rig.of(List.of(anArm("arm", "lift")))).adding(MechanismKind.LIFT));

        Rig.LiftMechanism lift = (Rig.LiftMechanism) one.mechanisms().get(1);
        assertEquals("lift2", lift.name().name());
        assertEquals("lift2", lift.lift().motorName().name());
        assertEquals(RevMotor.HD_HEX, lift.lift().motor());
        assertEquals(20, lift.lift().value(LiftValue.GEAR_RATIO), 0);
        assertEquals(LimitSwitches.none(), lift.switches());
    }

    @Test
    public void aMechanismsLimitSwitchesAreTouchSensorsAmongTheRigsDevices() {
        DeviceName liftDown = Valid.value(DeviceName.of("liftDown"));
        DeviceName liftUp = Valid.value(DeviceName.of("liftUp"));
        Lift lift = Valid.value(
                Lift.of(RevMotor.HD_HEX, Map.of(), Valid.value(DeviceName.of("lift")), RaiseDirection.RAISES));
        Rig rig = Valid.value(Rig.of(List.of(new Rig.LiftMechanism(
                Valid.value(MechanismName.of("lift")),
                lift,
                new LimitSwitches(Optional.of(liftDown), Optional.of(liftUp))))));

        assertEquals(
                List.of(
                        new Rig.Device(Valid.value(DeviceName.of("lift")), Rig.DeviceKind.MOTOR),
                        new Rig.Device(liftDown, Rig.DeviceKind.TOUCH_SENSOR),
                        new Rig.Device(liftUp, Rig.DeviceKind.TOUCH_SENSOR)),
                rig.devices());
    }

    @Test
    public void eachKindIsNamedAsTheFileAndTheRigTabNameIt() {
        assertEquals("arm", MechanismKind.ARM.asked());
        assertEquals("Arm", MechanismKind.ARM.label());
        assertEquals("lift", MechanismKind.LIFT.asked());
        assertEquals("Lift", MechanismKind.LIFT.label());
        assertEquals(MechanismKind.ARM, Valid.value(MechanismKind.named("arm")));
        assertEquals(MechanismKind.LIFT, Valid.value(MechanismKind.named("lift")));
        assertEquals("roller", MechanismKind.ROLLER.asked());
        assertEquals("Roller", MechanismKind.ROLLER.label());
        assertEquals("servo", MechanismKind.SERVO.asked());
        assertEquals("Servo", MechanismKind.SERVO.label());
        assertEquals("continuous_servo", MechanismKind.CONTINUOUS_SERVO.asked());
        assertEquals("Continuous servo", MechanismKind.CONTINUOUS_SERVO.label());
        assertEquals(
                "a mechanism's kind is arm, lift, roller, servo, continuous_servo, not 'trebuchet'",
                rejection(MechanismKind.named("trebuchet")));
    }

    @Test
    public void eachKindNamesTheWaysItsDirectionCanBeSet() {
        assertEquals(
                List.of(
                        new MechanismKind.Direction(
                                "raises", "Positive power raises it, with the motor's direction left forward."),
                        new MechanismKind.Direction(
                                "lowers", "Positive power lowers it, with the motor's direction left forward.")),
                MechanismKind.LIFT.directions());
        assertEquals(
                List.of(
                        new MechanismKind.Direction("counterclockwise", "Counterclockwise, as its tile draws it."),
                        new MechanismKind.Direction("clockwise", "Clockwise, as its tile draws it.")),
                MechanismKind.ROLLER.directions());
        assertEquals(MechanismKind.ROLLER.directions(), MechanismKind.CONTINUOUS_SERVO.directions());
    }

    @Test
    public void eachKindSetsOutItsOwnValuesAndOnlyAMotorsKindsHaveAMotorAndOnlyThoseWithStopsHaveSwitches() {
        assertEquals(List.of(RollerValue.values()), MechanismKind.ROLLER.settings());
        assertEquals(List.of(PositionServoValue.values()), MechanismKind.SERVO.settings());
        assertEquals(List.of(ContinuousServoValue.values()), MechanismKind.CONTINUOUS_SERVO.settings());
        assertEquals(List.of(ArmValue.values()), MechanismKind.ARM.settings());
        assertEquals(true, MechanismKind.ROLLER.turnedByAMotor());
        assertEquals(false, MechanismKind.SERVO.turnedByAMotor());
        assertEquals(false, MechanismKind.CONTINUOUS_SERVO.turnedByAMotor());
        assertEquals(true, MechanismKind.LIFT.stopsAtLimitSwitches());
        assertEquals(false, MechanismKind.ROLLER.stopsAtLimitSwitches());
        assertEquals(false, MechanismKind.SERVO.stopsAtLimitSwitches());
    }

    @Test
    public void aRollerAServoAndAContinuousServoAddedToARigAreEachTheDefaultOfItsKind() {
        Rig rig = Valid.value(Valid.value(
                        Valid.value(Valid.value(Rig.of(List.of())).adding(MechanismKind.ROLLER))
                                .adding(MechanismKind.SERVO))
                .adding(MechanismKind.CONTINUOUS_SERVO));

        Rig.RollerMechanism roller = (Rig.RollerMechanism) rig.mechanisms().get(0);
        assertEquals("roller", roller.roller().motorName().name());
        assertEquals(RevMotor.HD_HEX, roller.roller().motor());
        assertEquals(TurnDirection.COUNTERCLOCKWISE, roller.roller().direction());
        Rig.ServoMechanism servo = (Rig.ServoMechanism) rig.mechanisms().get(1);
        assertEquals("servo", servo.servo().servoName().name());
        Rig.ContinuousServoMechanism continuous =
                (Rig.ContinuousServoMechanism) rig.mechanisms().get(2);
        assertEquals("continuous_servo", continuous.servo().servoName().name());
        assertEquals(
                List.of(
                        new Rig.Device(Valid.value(DeviceName.of("roller")), Rig.DeviceKind.MOTOR),
                        new Rig.Device(Valid.value(DeviceName.of("servo")), Rig.DeviceKind.SERVO),
                        new Rig.Device(
                                Valid.value(DeviceName.of("continuous_servo")), Rig.DeviceKind.CONTINUOUS_SERVO)),
                rig.devices());
    }
}
