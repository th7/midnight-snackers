package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.Test;

public class RigDrivetrainTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final double FREE_SPEED_M_PER_S = 1.1780972;

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static DeviceName named(String name) {
        return Valid.value(DeviceName.of(name));
    }

    private static Map<DriveValue, Double> values(Object... pairs) {
        Map<DriveValue, Double> values = new EnumMap<>(DriveValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((DriveValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return values;
    }

    private static List<DriveMotor> mecanumMotors() {
        return List.of(
                new DriveMotor(DriveSlot.LEFT_FRONT, named("leftFront"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.RIGHT_FRONT, named("rightFront"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.LEFT_BACK, named("leftBack"), DriveDirection.DRIVES_FORWARD),
                new DriveMotor(DriveSlot.RIGHT_BACK, named("rightBack"), DriveDirection.DRIVES_FORWARD));
    }

    private static List<DriveMotor> tankMotors() {
        return List.of(
                new DriveMotor(DriveSlot.LEFT, named("left"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.LEFT_SECOND, named("left2"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.RIGHT, named("right"), DriveDirection.DRIVES_FORWARD),
                new DriveMotor(DriveSlot.RIGHT_SECOND, named("right2"), DriveDirection.DRIVES_FORWARD));
    }

    private static RigDrivetrain mecanum(Map<DriveValue, Double> values) {
        return Valid.value(RigDrivetrain.of(
                DriveLayout.MECANUM, RevMotor.HD_HEX, values, mecanumMotors(), Optional.empty(), List.of()));
    }

    private static RigDrivetrain mecanumWithDeadWheels() {
        return Valid.value(RigDrivetrain.of(
                DriveLayout.MECANUM,
                RevMotor.HD_HEX,
                values(),
                mecanumMotors(),
                Optional.empty(),
                List.of(
                        RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, named("rightBack")),
                        RigDeadWheel.byDefault(DeadWheelPlace.PERPENDICULAR, named("leftFront")))));
    }

    private static Map<DeviceName, MotorDrive> volts(Object... pairs) {
        Map<DeviceName, MotorDrive> drives = new HashMap<>();
        for (int i = 0; i < pairs.length; i += 2) {
            drives.put(named((String) pairs[i]), MotorDrive.driven(12 * ((Number) pairs[i + 1]).doubleValue()));
        }
        return drives;
    }

    private static Map<DeviceName, MotorDrive> mecanumPowers(
            double leftFront, double rightFront, double leftBack, double rightBack) {
        return volts("leftFront", leftFront, "rightFront", rightFront, "leftBack", leftBack, "rightBack", rightBack);
    }

    private static RigDrivetrain.Stepped run(
            RigDrivetrain drivetrain, RigDrivetrain.State from, Map<DeviceName, MotorDrive> drives, double seconds) {
        RigDrivetrain.Stepped stepped = new RigDrivetrain.Stepped(from, new HashMap<>());
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            stepped = drivetrain.step(stepped.state(), drives, LOOP);
        }
        return stepped;
    }

    private static RigDrivetrain.Stepped run(
            RigDrivetrain drivetrain, Map<DeviceName, MotorDrive> drives, double seconds) {
        return run(drivetrain, drivetrain.start(), drives, seconds);
    }

    private static RigDrivetrain fitted(RigDrivetrain drivetrain, double kS, double kV, double kA) {
        Map<FittedValue, Double> fit = new EnumMap<>(FittedValue.class);
        fit.put(FittedValue.KS, kS);
        fit.put(FittedValue.KV, kV);
        fit.put(FittedValue.KA, kA);
        return Valid.value(RunsOn.fitted(fit).map(drivetrain::runningOn));
    }

    @Test
    public void aMecanumByDefaultHasReginaldsMotorNamesAndDirectionsWithNoImuOrDeadWheels() {
        RigDrivetrain drivetrain = RigDrivetrain.byDefault(DriveLayout.MECANUM);

        assertEquals(mecanumMotors(), drivetrain.motors());
        assertEquals(RevMotor.HD_HEX, drivetrain.motor());
        assertEquals(20, drivetrain.value(DriveValue.GEAR_RATIO), 0);
        assertEquals(0.075, drivetrain.value(DriveValue.WHEEL_DIAMETER), 0);
        assertEquals(15, drivetrain.value(DriveValue.MASS), 0);
        assertEquals(0.35, drivetrain.value(DriveValue.TRACK_WIDTH), 0);
        assertEquals(0.3, drivetrain.value(DriveValue.WHEELBASE), 0);
        assertEquals(8, drivetrain.value(DriveValue.TRACTION), 0);
        assertEquals(Optional.empty(), drivetrain.imu());
        assertEquals(List.of(), drivetrain.deadWheels());
    }

    @Test
    public void aTankByDefaultHasOneMotorASideWhosePositivePowerDrivesTheLeftBackAndTheRightForward() {
        RigDrivetrain drivetrain = RigDrivetrain.byDefault(DriveLayout.TANK);

        assertEquals(
                List.of(
                        new DriveMotor(DriveSlot.LEFT, named("left"), DriveDirection.DRIVES_BACKWARD),
                        new DriveMotor(DriveSlot.RIGHT, named("right"), DriveDirection.DRIVES_FORWARD)),
                drivetrain.motors());
    }

    @Test
    public void aDrivetrainStartsStillAtTheOriginFacingAlongX() {
        RigDrivetrain.State start = mecanum(values()).start();

        assertEquals(0, start.x(), 0);
        assertEquals(0, start.y(), 0);
        assertEquals(0, start.heading(), 0);
        assertEquals(0, start.forward(), 0);
        assertEquals(0, start.left(), 0);
        assertEquals(0, start.turning(), 0);
    }

    @Test
    public void everyWheelDrivenForwardOnTwelveVoltsReachesTheMotorsFreeSpeedThroughTheGearsOnTheWheel() {
        RigDrivetrain.State state =
                run(mecanum(values()), mecanumPowers(-1, -1, 1, 1), 3).state();

        assertEquals(FREE_SPEED_M_PER_S, state.forward(), 1e-4);
        assertEquals(0, state.left(), 1e-9);
        assertEquals(0, state.turning(), 1e-9);
        assertEquals(0, state.y(), 1e-9);
        assertEquals(0, state.heading(), 1e-9);
        assertTrue("it went forward along x: " + state.x(), state.x() > 3);
    }

    @Test
    public void aMecanumStrafesLeftWhenItsLeftFrontAndRightBackWheelsTurnBackAndTheOthersForward() {
        RigDrivetrain.State state =
                run(mecanum(values()), mecanumPowers(1, -1, 1, -1), 3).state();

        assertEquals(FREE_SPEED_M_PER_S, state.left(), 1e-4);
        assertEquals(0, state.forward(), 1e-9);
        assertEquals(0, state.x(), 1e-9);
        assertEquals(0, state.heading(), 1e-9);
        assertTrue("it went left along y: " + state.y(), state.y() > 3);
    }

    @Test
    public void aMecanumTurnsOnTheSpotAtItsWheelSpeedOverHalfItsTrackWidthAndWheelbase() {
        RigDrivetrain.State state =
                run(mecanum(values()), mecanumPowers(1, -1, -1, 1), 3).state();

        assertEquals(FREE_SPEED_M_PER_S / 0.325, state.turning(), 1e-3);
        assertEquals(0, state.x(), 1e-9);
        assertEquals(0, state.y(), 1e-9);
    }

    @Test
    public void aWheelThatDrivesBackwardWhereTheCodeExpectsForwardVeersTheDrivetrain() {
        RigDrivetrain veering = Valid.value(RigDrivetrain.of(
                DriveLayout.MECANUM,
                RevMotor.HD_HEX,
                values(),
                List.of(
                        new DriveMotor(DriveSlot.LEFT_FRONT, named("leftFront"), DriveDirection.DRIVES_FORWARD),
                        new DriveMotor(DriveSlot.RIGHT_FRONT, named("rightFront"), DriveDirection.DRIVES_BACKWARD),
                        new DriveMotor(DriveSlot.LEFT_BACK, named("leftBack"), DriveDirection.DRIVES_FORWARD),
                        new DriveMotor(DriveSlot.RIGHT_BACK, named("rightBack"), DriveDirection.DRIVES_FORWARD)),
                Optional.empty(),
                List.of()));

        RigDrivetrain.State state = run(veering, mecanumPowers(-1, -1, 1, 1), 1).state();

        assertTrue("it turned left: " + state.heading(), state.heading() > 0.5);
    }

    @Test
    public void aWheelCannotSpeedItsShareOfTheDrivetrainUpFasterThanTheTraction() {
        RigDrivetrain.State slipping = run(mecanum(values(DriveValue.TRACTION, 2)), mecanumPowers(-1, -1, 1, 1), 0.5)
                .state();
        RigDrivetrain.State gripping = run(mecanum(values(DriveValue.TRACTION, 50)), mecanumPowers(-1, -1, 1, 1), 0.02)
                .state();

        assertEquals(1.0, slipping.forward(), 1e-9);
        assertTrue("with grip to spare it speeds up faster: " + gripping.forward(), gripping.forward() > 0.25);
    }

    @Test
    public void aDrivetrainWhoseMotorsBrakeAtZeroPowerStopsAndOneWhoseMotorsFloatRollsOn() {
        RigDrivetrain drivetrain = mecanum(values());
        RigDrivetrain.State moving =
                run(drivetrain, mecanumPowers(-1, -1, 1, 1), 2).state();
        Map<DeviceName, MotorDrive> floating = new HashMap<>();
        for (DriveMotor one : drivetrain.motors()) {
            floating.put(one.name(), MotorDrive.coasting());
        }

        RigDrivetrain.State braked =
                run(drivetrain, moving, mecanumPowers(0, 0, 0, 0), 2).state();
        RigDrivetrain.State rolled = run(drivetrain, moving, floating, 2).state();

        assertEquals(0, braked.forward(), 1e-6);
        assertEquals(moving.forward(), rolled.forward(), 1e-9);
    }

    @Test
    public void
            aMecanumOnReginaldsFrontFlywheelsFittedValuesTurnsEachWheelMotorAsThatFlywheelSpinsUnderTheSamePowerAndSupply() {
        Feedforward front =
                Valid.value(RobotDescription.reginalds().flywheels()).motor(Flywheels.Side.FRONT);
        RigDrivetrain drivetrain = fitted(mecanum(values()), 2.69, 0.004084, 0.00386);
        Power power = Valid.value(Power.of(0.8));
        double supply = 12.5;
        Map<DeviceName, MotorDrive> drives =
                mecanumPowers(-0.8 * supply / 12, -0.8 * supply / 12, 0.8 * supply / 12, 0.8 * supply / 12);

        RigDrivetrain.State state = drivetrain.start();
        Spin flywheel = Spin.still();
        for (int loop = 0; loop < 100; loop++) {
            state = drivetrain.step(state, drives, LOOP).state();
            flywheel = flywheel.next(front, power, supply, ZeroPower.BRAKE, LOOP);
            assertEquals(
                    "at loop " + loop,
                    flywheel.ticksPerSecond(),
                    drivetrain.count(state, named("leftBack")).ticksPerSecond(),
                    1e-6);
            assertEquals(
                    "at loop " + loop,
                    -flywheel.ticksPerSecond(),
                    drivetrain.count(state, named("leftFront")).ticksPerSecond(),
                    1e-6);
            assertEquals(
                    "at loop " + loop,
                    flywheel.ticks(),
                    drivetrain.count(state, named("rightBack")).ticks(),
                    1e-3);
        }
    }

    @Test
    public void
            onFittedValuesFullPowerSettlesEachWheelMotorWhereKvAndKsTakeTheWholeSupplyDrawingItsStallAmpsOverWhatIsLeft() {
        RigDrivetrain drivetrain = fitted(mecanum(values()), 2.69, 0.004084, 0.00386);

        RigDrivetrain.Stepped settled = run(drivetrain, mecanumPowers(-1, -1, 1, 1), 10);

        assertEquals(
                2279.6, drivetrain.count(settled.state(), named("leftBack")).ticksPerSecond(), 0.5);
        assertEquals(0.9591, settled.state().forward(), 1e-4);
        assertEquals(1.906, settled.amps().get(named("leftBack")), 0.001);
        assertEquals(-1.906, settled.amps().get(named("leftFront")), 0.001);
    }

    @Test
    public void onFittedValuesAWheelStillCannotSpeedItsShareOfTheDrivetrainUpFasterThanTheTraction() {
        RigDrivetrain slipping = fitted(mecanum(values(DriveValue.TRACTION, 2)), 0, 0.004, 0.00001);

        RigDrivetrain.State state =
                run(slipping, mecanumPowers(-1, -1, 1, 1), 0.5).state();

        assertEquals(1.0, state.forward(), 1e-9);
    }

    @Test
    public void onFittedValuesADrivetrainLeftToFloatSlowsByItsKsAloneAndStops() {
        RigDrivetrain drivetrain = fitted(mecanum(values()), 1, 0.004, 0.01);
        RigDrivetrain.State moving =
                run(drivetrain, mecanumPowers(-1, -1, 1, 1), 2).state();
        Map<DeviceName, MotorDrive> floating = new HashMap<>();
        for (DriveMotor one : drivetrain.motors()) {
            floating.put(one.name(), MotorDrive.coasting());
        }

        RigDrivetrain.Stepped slowing = drivetrain.step(moving, floating, LOOP);
        RigDrivetrain.State stopped = run(drivetrain, moving, floating, 20).state();

        assertEquals(
                2,
                drivetrain.count(moving, named("leftBack")).ticksPerSecond()
                        - drivetrain.count(slowing.state(), named("leftBack")).ticksPerSecond(),
                1e-9);
        assertEquals(0, slowing.amps().get(named("leftBack")), 0);
        assertEquals(0, stopped.forward(), 0);
    }

    @Test
    public void onFittedValuesASeedsStrayedSpeedRaisesWhereEachWheelMotorSettles() {
        RigDrivetrain drivetrain = fitted(mecanum(values()), 0, 0.004, 0.01);

        RigDrivetrain.State settled = drivetrain
                .step(drivetrain.start(), mecanumPowers(-1, -1, 1, 1), Valid.value(Seconds.of(100)), new Stray(1, 2, 1))
                .state();

        assertEquals(6000, drivetrain.count(settled, named("leftBack")).ticksPerSecond(), 0.01);
    }

    @Test
    public void onFittedValuesATankSideWithOneMotorDrivenAndItsSecondBrakedSettlesAtHalfTheSpeed() {
        RigDrivetrain tank = fitted(
                Valid.value(RigDrivetrain.of(
                        DriveLayout.TANK, RevMotor.HD_HEX, values(), tankMotors(), Optional.empty(), List.of())),
                0,
                0.004,
                0.001);

        RigDrivetrain.State both = run(tank, volts("left", -1, "left2", -1, "right", 1, "right2", 1), 10)
                .state();
        RigDrivetrain.State half = run(tank, volts("left", -1, "left2", 0, "right", 1, "right2", 0), 10)
                .state();

        assertEquals(3000, tank.count(both, named("right")).ticksPerSecond(), 0.01);
        assertEquals(1500, tank.count(half, named("right")).ticksPerSecond(), 0.01);
        assertEquals(0, half.turning(), 1e-9);
    }

    @Test
    public void aDrivetrainPutBackOnPhysicalValuesDrivesAsOneThatWasNeverFitted() {
        RigDrivetrain never = mecanum(values());
        RigDrivetrain back = fitted(never, 2.69, 0.004084, 0.00386).runningOn(RunsOn.physical());

        assertEquals(never, back);
        assertEquals(RunsOn.physical(), back.runsOn());
        assertEquals(
                run(never, mecanumPowers(-1, -1, 1, 1), 0.5).state().forward(),
                run(back, mecanumPowers(-1, -1, 1, 1), 0.5).state().forward(),
                0);
    }

    @Test
    public void aTankTurnsOnTheSpotWithOneSideDrivenForwardAndTheOtherBack() {
        RigDrivetrain tank = Valid.value(RigDrivetrain.of(
                DriveLayout.TANK, RevMotor.HD_HEX, values(), tankMotors(), Optional.empty(), List.of()));

        RigDrivetrain.State state = run(tank, volts("left", 1, "left2", 1, "right", 1, "right2", 1), 3)
                .state();

        assertEquals(FREE_SPEED_M_PER_S / 0.175, state.turning(), 1e-3);
        assertEquals(0, state.x(), 1e-9);
        assertEquals(0, state.y(), 1e-9);
        assertEquals(0, state.left(), 0);
    }

    @Test
    public void aTankNeverSlidesSideways() {
        RigDrivetrain tank = RigDrivetrain.byDefault(DriveLayout.TANK);

        RigDrivetrain.State state =
                run(tank, volts("left", -1, "right", 0.5), 3).state();

        assertEquals(0, state.left(), 0);
        assertTrue("it curved: " + state.heading(), Math.abs(state.heading()) > 0.5);
    }

    @Test
    public void eachMotorsEncoderCountsItsShaftAsItsWheelRollsTheWayPositivePowerDrivesIt() {
        RigDrivetrain drivetrain = mecanum(values());
        RigDrivetrain.State state =
                run(drivetrain, mecanumPowers(-1, -1, 1, 1), 1).state();

        double ticksPerMetre = 2376.7138;
        assertEquals(
                state.x() * ticksPerMetre,
                drivetrain.count(state, named("leftBack")).ticks(),
                1e-3);
        assertEquals(
                -state.x() * ticksPerMetre,
                drivetrain.count(state, named("leftFront")).ticks(),
                1e-3);
        assertEquals(
                state.forward() * ticksPerMetre,
                drivetrain.count(state, named("rightBack")).ticksPerSecond(),
                1e-3);
        assertEquals(Count.none(), drivetrain.count(state, named("intake")));
    }

    @Test
    public void aDeadWheelIsReadOnItsPortInPlaceOfThatMotorsOwnCount() {
        RigDrivetrain drivetrain = mecanumWithDeadWheels();
        RigDrivetrain.State forward =
                run(drivetrain, mecanumPowers(-1, -1, 1, 1), 1).state();
        RigDrivetrain.State left =
                run(drivetrain, mecanumPowers(1, -1, 1, -1), 1).state();

        double inPerTick = 0.0005433029;
        assertEquals(
                -forward.x() / 0.0254 / inPerTick,
                drivetrain.count(forward, named("rightBack")).ticks(),
                1e-6);
        assertEquals(0, drivetrain.count(forward, named("leftFront")).ticks(), 1e-6);
        assertEquals(
                -left.y() / 0.0254 / inPerTick,
                drivetrain.count(left, named("leftFront")).ticks(),
                1e-6);
        assertEquals(
                -left.left() / 0.0254 / inPerTick,
                drivetrain.count(left, named("leftFront")).ticksPerSecond(),
                1e-6);
    }

    @Test
    public void aDeadWheelOffTheCentreCountsTheTurnAsWellAsTheLine() {
        RigDrivetrain drivetrain = mecanumWithDeadWheels();

        RigDrivetrain.State turned =
                run(drivetrain, mecanumPowers(1, -1, -1, 1), 0.5).state();

        double inPerTick = 0.0005433029;
        assertEquals(
                turned.heading() * -3.5 / inPerTick * -1,
                drivetrain.count(turned, named("leftFront")).ticks(),
                1e-6);
    }

    @Test
    public void eachMotorDrawsCurrentFromItsVoltsAndHowFastItsWheelTurns() {
        RigDrivetrain drivetrain = mecanum(values());

        RigDrivetrain.Stepped atRest = drivetrain.step(drivetrain.start(), mecanumPowers(-1, -1, 1, 1), LOOP);
        RigDrivetrain.Stepped atSpeed = run(drivetrain, mecanumPowers(-1, -1, 1, 1), 3);

        assertTrue(
                "it starts near stall: " + atRest.amps().get(named("leftBack")),
                atRest.amps().get(named("leftBack")) > 6);
        assertEquals(0, atSpeed.amps().get(named("leftBack")), 1e-3);
        assertEquals(0, atSpeed.amps().get(named("leftFront")), 1e-3);
    }

    @Test
    public void aMecanumHasExactlyItsFourWheelsMotors() {
        List<DriveMotor> three = new ArrayList<>(mecanumMotors());
        three.remove(3);
        List<DriveMotor> tankish = new ArrayList<>(mecanumMotors());
        tankish.add(new DriveMotor(DriveSlot.LEFT, named("left"), DriveDirection.DRIVES_FORWARD));
        List<DriveMotor> twice = new ArrayList<>(mecanumMotors());
        twice.add(new DriveMotor(DriveSlot.LEFT_FRONT, named("again"), DriveDirection.DRIVES_FORWARD));

        assertEquals(
                "a mecanum drivetrain has a right_back motor",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM, RevMotor.HD_HEX, values(), three, Optional.empty(), List.of())));
        assertEquals(
                "a mecanum drivetrain has no left motor",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM, RevMotor.HD_HEX, values(), tankish, Optional.empty(), List.of())));
        assertEquals(
                "a drivetrain has one left_front motor, not two",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM, RevMotor.HD_HEX, values(), twice, Optional.empty(), List.of())));
    }

    @Test
    public void aTankHasALeftAndARightMotorAndMayHaveASecondOnEitherSide() {
        List<DriveMotor> oneSide =
                List.of(new DriveMotor(DriveSlot.LEFT, named("left"), DriveDirection.DRIVES_FORWARD));
        List<DriveMotor> lopsided = List.of(
                new DriveMotor(DriveSlot.LEFT, named("left"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.LEFT_SECOND, named("left2"), DriveDirection.DRIVES_BACKWARD),
                new DriveMotor(DriveSlot.RIGHT, named("right"), DriveDirection.DRIVES_FORWARD));

        assertEquals(
                "a tank drivetrain has a right motor",
                rejection(RigDrivetrain.of(
                        DriveLayout.TANK, RevMotor.HD_HEX, values(), oneSide, Optional.empty(), List.of())));
        assertEquals(
                3,
                Valid.value(RigDrivetrain.of(
                                DriveLayout.TANK, RevMotor.CORE_HEX, values(), lopsided, Optional.empty(), List.of()))
                        .motors()
                        .size());
    }

    @Test
    public void eachValueIsHeldToItsRange() {
        assertEquals(
                "Traction is from 0.1 to 50.0 m/s^2, not 0.0",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM,
                        RevMotor.HD_HEX,
                        values(DriveValue.TRACTION, 0),
                        mecanumMotors(),
                        Optional.empty(),
                        List.of())));
        assertEquals(
                "Inches per tick is from 1.0E-5 to 0.1 in, not 0.0",
                rejection(
                        RigDeadWheel.of(DeadWheelPlace.PARALLEL, named("rightBack"), 0, 0, DeadWheelCount.COUNTS_UP)));
        assertEquals(
                "Offset from the center is from -1.0 to 1.0 m, not 2.0",
                rejection(RigDeadWheel.of(
                        DeadWheelPlace.PERPENDICULAR, named("rightBack"), 0.001, 2, DeadWheelCount.COUNTS_UP)));
    }

    @Test
    public void aDeadWheelIsReadOnTheEncoderPortOfOneOfTheDrivetrainsMotorsAndNoTwoShareOne() {
        assertEquals(
                "the parallel dead wheel is read on the encoder port of one of the drivetrain's motors, [leftFront,"
                        + " rightFront, leftBack, rightBack], not on 'intake'",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM,
                        RevMotor.HD_HEX,
                        values(),
                        mecanumMotors(),
                        Optional.empty(),
                        List.of(RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, named("intake"))))));
        assertEquals(
                "the dead wheels are read on different encoder ports, not both on 'leftBack'",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM,
                        RevMotor.HD_HEX,
                        values(),
                        mecanumMotors(),
                        Optional.empty(),
                        List.of(
                                RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, named("leftBack")),
                                RigDeadWheel.byDefault(DeadWheelPlace.PERPENDICULAR, named("leftBack"))))));
        assertEquals(
                "a drivetrain has one parallel dead wheel at most, not two",
                rejection(RigDrivetrain.of(
                        DriveLayout.MECANUM,
                        RevMotor.HD_HEX,
                        values(),
                        mecanumMotors(),
                        Optional.empty(),
                        List.of(
                                RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, named("leftBack")),
                                RigDeadWheel.byDefault(DeadWheelPlace.PARALLEL, named("rightBack"))))));
    }

    @Test
    public void eachWheelsDirectionAndEachDeadWheelsCountAreNamedAsTheFileNamesThem() {
        assertEquals("drives_forward", DriveDirection.DRIVES_FORWARD.asked());
        assertEquals(DriveDirection.DRIVES_BACKWARD, Valid.value(DriveDirection.named("drives_backward")));
        assertEquals(DriveDirection.DRIVES_BACKWARD, DriveDirection.DRIVES_FORWARD.reversed());
        assertEquals(
                "a wheel's direction is drives_forward or drives_backward, not 'up'",
                rejection(DriveDirection.named("up")));
        assertEquals("counts_up", DeadWheelCount.COUNTS_UP.asked());
        assertEquals(DeadWheelCount.COUNTS_UP, DeadWheelCount.COUNTS_DOWN.reversed());
        assertEquals(
                "a dead wheel counts_up or counts_down, not 'sideways'", rejection(DeadWheelCount.named("sideways")));
        assertEquals(
                "parallel_in_per_tick",
                DeadWheelValue.inPerTick(DeadWheelPlace.PARALLEL).asked());
        assertEquals(
                "perpendicular_offset_m",
                DeadWheelValue.offset(DeadWheelPlace.PERPENDICULAR).asked());
    }
}
