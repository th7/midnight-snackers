package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.Test;

public class RigWorldTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final DeviceName ARM = Valid.value(DeviceName.of("arm"));
    private static final RigConditions STIFF = Valid.value(RigConditions.of(
            Map.of(RigCondition.RESISTANCE_OHMS, 0.0, RigCondition.DRAIN_VOLTS_PER_SECOND, 0.0),
            DeviceName.controlHub()));

    private static Rig stiffRig(List<Rig.Mechanism> mechanisms) {
        return Valid.value(Rig.of(mechanisms, STIFF));
    }

    private static Rig rigOf(RevMotor motor, RaiseDirection direction) {
        return rigOf(motor, direction, new HashMap<>());
    }

    private static Rig rigOf(RevMotor motor, RaiseDirection direction, Map<ArmValue, Double> values) {
        Arm arm = Valid.value(Arm.of(motor, values, ARM, direction));
        return stiffRig(List.of(new Rig.ArmMechanism(Valid.value(MechanismName.of("arm")), arm)));
    }

    private static Map<DeviceName, RigWorld.Asked> powered(MotorType type, double power, ZeroPower zeroPower) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                ARM,
                new RigWorld.Asked(
                        new HubPort.Wrote(
                                type,
                                Sense.FORWARD,
                                RunMode.RUN_WITHOUT_ENCODER,
                                new Written.Powered(power),
                                new HubPort.Target(0, TargetTolerance.sdkDefault())),
                        zeroPower));
        return asked;
    }

    private static RigWorld run(RigWorld world, Map<DeviceName, RigWorld.Asked> asked, double seconds) {
        RigWorld now = world;
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            now = Valid.value(now.step(asked, LOOP));
        }
        return now;
    }

    private static RigWorld.ArmReading only(RigWorld world) {
        return world.arms().get(0);
    }

    @Test
    public void eachArmStartsStillAtItsStartAngleAgainstAStopIfItStartsAtOne() {
        RigWorld.ArmReading reading = only(RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES)));

        assertEquals("arm", reading.name().name());
        assertEquals(-30, reading.degrees(), 1e-9);
        assertEquals(0, reading.degreesPerSecond(), 0);
        assertEquals(0, reading.power(), 0);
        assertEquals(0, reading.amps(), 0);
        assertEquals(HardStop.LOWER, reading.stop());
        assertFalse(reading.busy());
    }

    @Test
    public void halfPowerRaisesAnHdHexArmToItsUpperStopWhereItsCurrentClimbsToStallAtHalfTheBattery() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES)),
                powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE),
                3);

        assertEquals(HardStop.UPPER, only(raised).stop());
        assertEquals(90, only(raised).degrees(), 1e-9);
        assertEquals(8.5 / 2, only(raised).amps(), 1e-9);
        assertEquals(0.5, only(raised).power(), 0);
    }

    @Test
    public void positivePowerRaisesAnArmSetToRaiseWhicheverWayTheSdkDeclaresItsMotorToTurn() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.CORE_HEX, RaiseDirection.RAISES)),
                powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE),
                15);

        assertEquals(HardStop.UPPER, only(raised).stop());
        assertEquals(1, only(raised).power(), 0);
    }

    @Test
    public void anArmLeftAtNoPowerBelowItsUpperStopFallsToItsLowerStop() {
        Map<ArmValue, Double> leaning = new HashMap<>();
        leaning.put(ArmValue.UPPER_STOP, 60.0);
        RigWorld world = RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES, leaning));
        RigWorld raised = run(world, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE), 3);

        RigWorld falling = run(raised, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0, ZeroPower.BRAKE), 0.2);
        RigWorld fallen = run(raised, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0, ZeroPower.BRAKE), 10);

        assertEquals(HardStop.NONE, only(falling).stop());
        assertTrue(only(falling).degreesPerSecond() + " deg/s", only(falling).degreesPerSecond() < 0);
        assertEquals(HardStop.LOWER, only(fallen).stop());
        assertEquals(-30, only(fallen).degrees(), 1e-9);
        assertEquals(0, only(fallen).amps(), 1e-9);
    }

    @Test
    public void itsMotorReportsTheMotorShaftCountedAsTheSdkMotorTypeCountsIt() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES)),
                powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE),
                3);
        RigWorld core = run(
                RigWorld.of(rigOf(RevMotor.CORE_HEX, RaiseDirection.RAISES)),
                powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE),
                15);

        Encoder hd = raised.reports(powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE))
                .get(ARM)
                .encoder();
        Encoder coreHex = core.reports(powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE))
                .get(ARM)
                .encoder();

        assertEquals(60 * 28 * 120 / 360, hd.position());
        assertEquals(0, hd.velocity(), 0);
        assertEquals(60 * 288 * 120 / 360, coreHex.position());
    }

    @Test
    public void aMotorNotWrittenToIsLeftAtNoPower() {
        RigWorld world = RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES));

        RigWorld after = run(world, new HashMap<>(), 1);

        assertEquals(HardStop.LOWER, only(after).stop());
        assertEquals(0, only(after).power(), 0);
    }

    private static Map<DeviceName, RigWorld.Asked> toPosition(DeviceName motor, int ticks, double power) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                motor,
                new RigWorld.Asked(
                        new HubPort.Wrote(
                                MotorType.ULTRAPLANETARY_HD_HEX,
                                Sense.FORWARD,
                                RunMode.RUN_TO_POSITION,
                                new Written.Powered(power),
                                new HubPort.Target(ticks, TargetTolerance.sdkDefault())),
                        ZeroPower.BRAKE));
        return asked;
    }

    @Test
    public void inRunToPositionAnArmMovesToItsTargetAndSettlesThereNoLongerBusy() {
        Map<DeviceName, RigWorld.Asked> asked = toPosition(ARM, 300, 0.6);
        RigWorld world = RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES));

        RigWorld moving = run(world, asked, 0.1);
        RigWorld settled = run(world, asked, 3);
        RigWorld later = run(settled, asked, 2);

        assertTrue(moving.reports(asked).get(ARM).busy());
        assertTrue(only(moving).busy());
        assertTrue(only(moving).degreesPerSecond() + " deg/s", only(moving).degreesPerSecond() > 0);
        for (RigWorld still : List.of(settled, later)) {
            RigWorld.Reported reported = still.reports(asked).get(ARM);
            assertEquals(300, reported.encoder().position(), 5);
            assertEquals(0, reported.encoder().velocity(), 0);
            assertFalse(reported.busy());
            assertFalse(only(still).busy());
            assertEquals(HardStop.NONE, only(still).stop());
        }
    }

    @Test
    public void inRunToPositionATargetBeyondAStopDrivesTheArmIntoItWhereItStallsStillBusy() {
        Map<DeviceName, RigWorld.Asked> asked = toPosition(ARM, 3000, 0.6);

        RigWorld stalled = run(RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES)), asked, 5);

        assertEquals(HardStop.UPPER, only(stalled).stop());
        assertEquals(90, only(stalled).degrees(), 1e-9);
        assertEquals(8.5, only(stalled).amps(), 1e-9);
        assertEquals(
                120 * 28 * 60 / 360, stalled.reports(asked).get(ARM).encoder().position());
        assertTrue(stalled.reports(asked).get(ARM).busy());
        assertTrue(only(stalled).busy());
    }

    @Test
    public void outsideRunToPositionAMotorIsNeverBusy() {
        Map<DeviceName, RigWorld.Asked> asked = powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE);

        RigWorld raised = run(RigWorld.of(rigOf(RevMotor.HD_HEX, RaiseDirection.RAISES)), asked, 1);

        assertFalse(raised.reports(asked).get(ARM).busy());
    }

    private static final DeviceName LIFT = Valid.value(DeviceName.of("lift"));
    private static final DeviceName LIFT_DOWN = Valid.value(DeviceName.of("liftDown"));
    private static final DeviceName LIFT_UP = Valid.value(DeviceName.of("liftUp"));

    private static Rig aLiftWithSwitches(double start) {
        Map<LiftValue, Double> values = new HashMap<>();
        values.put(LiftValue.START, start);
        Lift lift = Valid.value(Lift.of(RevMotor.HD_HEX, values, LIFT, RaiseDirection.RAISES));
        return stiffRig(List.of(new Rig.LiftMechanism(
                Valid.value(MechanismName.of("lift")),
                lift,
                new LimitSwitches(Optional.of(LIFT_DOWN), Optional.of(LIFT_UP)))));
    }

    private static Map<DeviceName, RigWorld.Asked> liftPowered(double power) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                LIFT,
                new RigWorld.Asked(
                        new HubPort.Wrote(
                                MotorType.ULTRAPLANETARY_HD_HEX,
                                Sense.FORWARD,
                                RunMode.RUN_WITHOUT_ENCODER,
                                new Written.Powered(power),
                                new HubPort.Target(0, TargetTolerance.sdkDefault())),
                        ZeroPower.BRAKE));
        return asked;
    }

    private static Map<DeviceName, Boolean> pressed(RigWorld world) {
        Map<DeviceName, Boolean> pressed = new HashMap<>();
        for (RigWorld.SwitchReading reading : world.switches()) {
            pressed.put(reading.name(), reading.pressed());
        }
        return pressed;
    }

    @Test
    public void aLiftsSwitchesArePressedOnlyWhileItsCarriageIsAtTheirStop() {
        RigWorld world = RigWorld.of(aLiftWithSwitches(0));
        assertEquals(Map.of(LIFT_DOWN, true, LIFT_UP, false), pressed(world));
        assertEquals(
                new RigWorld.SwitchReading(LIFT_DOWN, Valid.value(MechanismName.of("lift")), HardStop.LOWER, true),
                world.switches().get(0));

        RigWorld rising = run(world, liftPowered(0.5), 0.1);
        assertEquals(Map.of(LIFT_DOWN, false, LIFT_UP, false), pressed(rising));

        RigWorld raised = run(world, liftPowered(0.5), 3);
        assertEquals(Map.of(LIFT_DOWN, false, LIFT_UP, true), pressed(raised));
        assertEquals(0.6, raised.lifts().get(0).metres(), 1e-12);
        assertEquals(8.5 / 2, raised.lifts().get(0).amps(), 1e-9);
    }

    @Test
    public void aLiftHeldAtNoPowerMidTravelFallsToItsLowerStopAndPressesTheSwitchThere() {
        RigWorld world = RigWorld.of(aLiftWithSwitches(0.3));

        RigWorld falling = run(world, liftPowered(0), 1);
        RigWorld fallen = run(world, liftPowered(0), 30);

        RigWorld.LiftReading early = falling.lifts().get(0);
        assertTrue(early.metres() + " m", early.metres() < 0.3 && early.metres() > 0);
        assertTrue(early.metresPerSecond() + " m/s", early.metresPerSecond() < 0);
        assertEquals(HardStop.LOWER, fallen.lifts().get(0).stop());
        assertEquals(0, fallen.lifts().get(0).metres(), 0);
        assertEquals(Map.of(LIFT_DOWN, true, LIFT_UP, false), pressed(fallen));
    }

    @Test
    public void aLiftsMotorReportsTheMotorShaftWoundOntoTheSpool() {
        RigWorld raised = run(RigWorld.of(aLiftWithSwitches(0)), liftPowered(1), 3);

        Encoder lift = raised.reports(liftPowered(1)).get(LIFT).encoder();

        assertEquals(Math.round(0.6 / (Math.PI * 0.04) * 20 * 28), lift.position());
    }

    @Test
    public void inRunToPositionALiftRunsItsCarriageToItsTargetAndSettlesThereNoLongerBusy() {
        Map<DeviceName, RigWorld.Asked> asked = toPosition(LIFT, 2000, 0.6);

        RigWorld settled = run(RigWorld.of(aLiftWithSwitches(0)), asked, 4);

        assertEquals(2000, settled.reports(asked).get(LIFT).encoder().position(), 5);
        assertFalse(settled.reports(asked).get(LIFT).busy());
        assertFalse(settled.lifts().get(0).busy());
        assertEquals(HardStop.NONE, settled.lifts().get(0).stop());
    }

    private static final DeviceName ROLLER = Valid.value(DeviceName.of("roller"));
    private static final DeviceName WRIST = Valid.value(DeviceName.of("wrist"));
    private static final DeviceName SPINNER = Valid.value(DeviceName.of("spinner"));

    private static Rig aRollerAServoAndASpinner() {
        Roller roller = Valid.value(Roller.of(RevMotor.HD_HEX, Map.of(), ROLLER, TurnDirection.COUNTERCLOCKWISE));
        PositionServo wrist = Valid.value(PositionServo.of(Map.of(), WRIST, TurnDirection.COUNTERCLOCKWISE));
        ContinuousServo spinner = Valid.value(ContinuousServo.of(Map.of(), SPINNER, TurnDirection.COUNTERCLOCKWISE));
        return stiffRig(List.of(
                new Rig.RollerMechanism(Valid.value(MechanismName.of("roller")), roller),
                new Rig.ServoMechanism(Valid.value(MechanismName.of("wrist")), wrist),
                new Rig.ContinuousServoMechanism(Valid.value(MechanismName.of("spinner")), spinner)));
    }

    private static Map<DeviceName, RigWorld.Asked> rollerPowered(double power) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                ROLLER,
                new RigWorld.Asked(
                        new HubPort.Wrote(
                                MotorType.ULTRAPLANETARY_HD_HEX,
                                Sense.FORWARD,
                                RunMode.RUN_WITHOUT_ENCODER,
                                new Written.Powered(power),
                                new HubPort.Target(0, TargetTolerance.sdkDefault())),
                        ZeroPower.BRAKE));
        return asked;
    }

    private static Map<DeviceName, ServoSignal> pulses(double wrist, double spinner) {
        Map<DeviceName, ServoSignal> pulses = new HashMap<>();
        pulses.put(WRIST, Valid.value(ServoPort.unwritten().pulsed(wrist)).signal());
        pulses.put(SPINNER, Valid.value(ServoPort.unwritten().pulsed(spinner)).signal());
        return pulses;
    }

    private static RigWorld run(
            RigWorld world,
            Map<DeviceName, RigWorld.Asked> asked,
            Map<DeviceName, ServoSignal> pulses,
            double seconds) {
        RigWorld now = world;
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            now = Valid.value(now.step(asked, pulses, LOOP));
        }
        return now;
    }

    @Test
    public void aRollerAtFullPowerSpinsUpToItsFreeSpeedThroughItsGearAsItsCurrentFalls() {
        RigWorld world = RigWorld.of(aRollerAServoAndASpinner());

        RigWorld.RollerReading early =
                run(world, rollerPowered(1), Map.of(), 0.1).rollers().get(0);
        RigWorld.RollerReading settled =
                run(world, rollerPowered(1), Map.of(), 2).rollers().get(0);

        assertEquals("roller", early.name().name());
        assertEquals(ROLLER, early.motor());
        assertEquals(1, early.power(), 0);
        assertTrue(early.rpm() + " rpm", early.rpm() > 500 && early.rpm() < 700);
        assertTrue(early.amps() + " A", early.amps() > 3 && early.amps() < 5);
        assertEquals(1200, settled.rpm(), 0.1);
        assertTrue(settled.amps() + " A", settled.amps() < 0.01);
        assertEquals(
                2800,
                run(world, rollerPowered(1), Map.of(), 2)
                        .reports(rollerPowered(1))
                        .get(ROLLER)
                        .encoder()
                        .velocity(),
                1);
    }

    @Test
    public void aServoSlewsToThePulseItHearsAndAContinuousServoTurnsAtTheShareOfFullSpeedItsPulseAsks() {
        RigWorld world = RigWorld.of(aRollerAServoAndASpinner());

        RigWorld slewing = run(world, Map.of(), pulses(2500, 2400), 0.1);
        RigWorld settled = run(world, Map.of(), pulses(2500, 2400), 1);

        RigWorld.ServoReading wrist = slewing.servos().get(0);
        assertEquals("wrist", wrist.name().name());
        assertEquals(WRIST, wrist.servo());
        assertEquals(135, wrist.commandedDegrees(), 1e-9);
        assertEquals(60 / 0.168 * 0.1, wrist.degrees(), 1e-6);
        assertEquals(135, settled.servos().get(0).degrees(), 1e-9);
        RigWorld.ContinuousServoReading spinner = settled.continuousServos().get(0);
        assertEquals("spinner", spinner.name().name());
        assertEquals(SPINNER, spinner.servo());
        assertEquals(2400, spinner.pulse(), 0);
        assertEquals(54, spinner.rpm(), 1e-9);
    }

    @Test
    public void aServoHearingNothingHoldsItsStartAndAContinuousServoStandsStill() {
        RigWorld still = run(RigWorld.of(aRollerAServoAndASpinner()), Map.of(), Map.of(), 1);

        assertEquals(0, still.servos().get(0).degrees(), 0);
        assertEquals(0, still.continuousServos().get(0).rpm(), 0);
        assertEquals(0, still.continuousServos().get(0).pulse(), 0);
        assertEquals(0, still.rollers().get(0).rpm(), 0);
        assertEquals(0, still.rollers().get(0).power(), 0);
    }

    private static Rig mecanumRig(RevMotor motor) {
        RigDrivetrain drivetrain = Valid.value(RigDrivetrain.of(
                DriveLayout.MECANUM,
                motor,
                new HashMap<>(),
                RigDrivetrain.byDefault(DriveLayout.MECANUM).motors(),
                Optional.of(new RigImu(Valid.value(DeviceName.of("imu")), HubMounting.reginalds())),
                List.of(RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, Valid.value(DeviceName.of("rightBack"))))));
        return Valid.value(
                Rig.of(List.of(new Rig.DrivetrainMechanism(Valid.value(MechanismName.of("drivetrain")), drivetrain))));
    }

    private static Map<DeviceName, RigWorld.Asked> wheels(
            MotorType type, double leftFront, double rightFront, double leftBack, double rightBack) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        String[] names = {"leftFront", "rightFront", "leftBack", "rightBack"};
        double[] powers = {leftFront, rightFront, leftBack, rightBack};
        for (int i = 0; i < names.length; i++) {
            asked.put(
                    Valid.value(DeviceName.of(names[i])),
                    new RigWorld.Asked(
                            new HubPort.Wrote(
                                    type,
                                    i < 2 ? Sense.REVERSE : Sense.FORWARD,
                                    RunMode.RUN_WITHOUT_ENCODER,
                                    new Written.Powered(powers[i]),
                                    new HubPort.Target(0, TargetTolerance.sdkDefault())),
                            ZeroPower.BRAKE));
        }
        return asked;
    }

    @Test
    public void aDrivetrainStartsStillAtTheOriginWithEachMotorAtNoPower() {
        RigWorld.DrivetrainReading reading =
                RigWorld.of(mecanumRig(RevMotor.HD_HEX)).drivetrains().get(0);

        assertEquals("drivetrain", reading.name().name());
        assertEquals(DriveLayout.MECANUM, reading.layout());
        assertEquals(0, reading.x(), 0);
        assertEquals(0, reading.y(), 0);
        assertEquals(0, reading.headingDegrees(), 0);
        assertEquals(4, reading.motors().size());
        assertEquals(DriveSlot.LEFT_FRONT, reading.motors().get(0).slot());
        assertEquals(0, reading.motors().get(0).power(), 0);
    }

    @Test
    public void codeThatReversesItsLeftFrontAndRightFrontMotorsAsReginaldsDoesDrivesItsDefaultMecanumStraightAhead() {
        for (RevMotor motor : RevMotor.values()) {
            RigWorld driven = run(RigWorld.of(mecanumRig(motor)), wheels(motor.configuredAs(), 0.5, 0.5, 0.5, 0.5), 2);

            RigWorld.DrivetrainReading reading = driven.drivetrains().get(0);
            assertTrue(motor + " drove it forward: " + reading.x(), reading.x() > 0.01);
            assertEquals(motor + " drove it straight", 0, reading.y(), 1e-9);
            assertEquals(0, reading.headingDegrees(), 1e-9);
            assertEquals(-0.5, reading.motors().get(0).power(), 0);
            assertEquals(0.5, reading.motors().get(2).power(), 0);
        }
    }

    @Test
    public void aDrivetrainsMotorsReportTheirShaftsAndADeadWheelsPortReportsTheDeadWheel() {
        Map<DeviceName, RigWorld.Asked> asked = wheels(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, 0.5, 0.5, 0.5);
        RigWorld driven = run(RigWorld.of(mecanumRig(RevMotor.HD_HEX)), asked, 1);
        double metres = driven.drivetrains().get(0).x();

        Map<DeviceName, RigWorld.Reported> reports = driven.reports(asked);

        assertEquals(
                Math.round(metres * 2376.7138),
                reports.get(Valid.value(DeviceName.of("leftBack"))).encoder().position(),
                1);
        assertEquals(
                Math.round(metres * 2376.7138),
                reports.get(Valid.value(DeviceName.of("leftFront"))).encoder().position(),
                1);
        assertEquals(
                Math.round(-metres / 0.0254 / 0.0005433029),
                reports.get(Valid.value(DeviceName.of("rightBack"))).encoder().position(),
                1);
    }
}
