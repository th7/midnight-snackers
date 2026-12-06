package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.exception.TargetPositionNotSetException;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.simcore.HardStop;
import org.firstinspires.ftc.teamcode.simcore.Rig;
import org.firstinspires.ftc.teamcode.simcore.RigName;
import org.firstinspires.ftc.teamcode.simcore.RigWorld;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SimRigTest {
    private static final String AN_ARM = "{\"format\":1,\"mechanisms\":[{\"kind\":\"arm\",\"name\":\"arm\","
            + "\"motor\":\"REV HD Hex (bare)\",\"motor_name\":\"arm\",\"direction\":\"raises\",\"gear_ratio\":60,"
            + "\"mass_kg\":0.5,\"pivot_to_mass_m\":0.2,\"lower_stop_deg\":-30,\"upper_stop_deg\":90,"
            + "\"start_deg\":START}]}";

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private final List<String> said = new ArrayList<>();

    static final class PowersTheArm extends OpMode {
        private final double power;
        DcMotorEx arm;
        DcMotorEx leftFront;
        Servo claw;
        VoltageSensor battery;
        final List<Integer> leftFrontRead = new ArrayList<>();
        final List<Double> volts = new ArrayList<>();

        PowersTheArm(double power) {
            this.power = power;
        }

        @Override
        public void init() {
            arm = hardwareMap.get(DcMotorEx.class, "arm");
            arm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
            claw = hardwareMap.servo.get("claw");
            battery = hardwareMap.voltageSensor.iterator().next();
        }

        @Override
        public void loop() {
            arm.setPower(power);
            leftFront.setPower(1);
            claw.setPosition(0.7);
            leftFrontRead.add(leftFront.getCurrentPosition());
            volts.add(battery.getVoltage());
        }
    }

    static final class RunsTheArmTo extends OpMode {
        private final int target;
        DcMotorEx arm;
        final List<Boolean> busy = new ArrayList<>();
        final List<Integer> position = new ArrayList<>();

        RunsTheArmTo(int target) {
            this.target = target;
        }

        @Override
        public void init() {
            arm = hardwareMap.get(DcMotorEx.class, "arm");
            arm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            arm.setTargetPosition(target);
            arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            arm.setPower(0.6);
        }

        @Override
        public void loop() {
            busy.add(arm.isBusy());
            position.add(arm.getCurrentPosition());
        }
    }

    static final class RunsTheArmToNoTarget extends OpMode {
        @Override
        public void init() {
            DcMotorEx arm = hardwareMap.get(DcMotorEx.class, "arm");
            arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            arm.setPower(0.6);
        }

        @Override
        public void loop() {}
    }

    static Rig rigStartingAt(double degrees) {
        return Valid.value(SimRigs.read(AN_ARM.replace("START", String.valueOf(degrees))));
    }

    private List<SimRecording.Tick> run(Rig rig, OpMode opMode, double seconds) {
        SimRig sim =
                new SimRig(new SimDriverStation.Placement.OnARig(Valid.value(RigName.of("arm-test")), rig), said::add);
        return SimRunner.record(
                        new SimRecording("PowersTheArm", SimCatalog.TELEOP),
                        opMode,
                        sim,
                        seconds,
                        folder.getRoot().toPath(),
                        new SimDriverStation(),
                        SimRunner.Pace.FASTEST)
                .ticks();
    }

    private static RigWorld.ArmReading armAt(SimRecording.Tick tick) {
        return ((SimRecording.Where.OnARig) tick.where).readings().arms().get(0);
    }

    private static final String A_LIFT = "{\"format\":2,\"mechanisms\":[{\"kind\":\"lift\",\"name\":\"lift\","
            + "\"motor\":\"REV HD Hex (bare)\",\"motor_name\":\"lift\",\"direction\":\"raises\","
            + "\"lower_switch\":\"liftDown\",\"gear_ratio\":20,\"spool_diameter_m\":0.04,\"mass_kg\":1,"
            + "\"lower_stop_m\":0,\"upper_stop_m\":0.6,\"start_m\":0.3}]}";

    private static final String A_MECANUM = "{\"format\":3,\"mechanisms\":[{\"kind\":\"mecanum\","
            + "\"name\":\"drivetrain\",\"motor\":\"REV HD Hex (bare)\",\"left_front\":\"leftFront\","
            + "\"left_front_direction\":\"drives_backward\",\"right_front\":\"rightFront\","
            + "\"right_front_direction\":\"drives_backward\",\"left_back\":\"leftBack\","
            + "\"left_back_direction\":\"drives_forward\",\"right_back\":\"rightBack\","
            + "\"right_back_direction\":\"drives_forward\",\"gear_ratio\":20,\"wheel_diameter_m\":0.075,"
            + "\"mass_kg\":15,\"track_width_m\":0.35,\"wheelbase_m\":0.3,\"traction_m_s2\":8,"
            + "\"imu\":\"imu\",\"imu_logo\":\"RIGHT\",\"imu_usb\":\"UP\","
            + "\"parallel_port\":\"rightBack\",\"parallel_direction\":\"counts_down\","
            + "\"parallel_in_per_tick\":0.0005433029,\"parallel_offset_m\":-0.00635,"
            + "\"perpendicular_port\":\"leftFront\",\"perpendicular_direction\":\"counts_down\","
            + "\"perpendicular_in_per_tick\":0.0005433029,\"perpendicular_offset_m\":-0.0889}]}";

    private static final String A_TANK = "{\"format\":3,\"mechanisms\":[{\"kind\":\"tank\","
            + "\"name\":\"drivetrain\",\"motor\":\"REV HD Hex (bare)\",\"left\":\"left\","
            + "\"left_direction\":\"drives_backward\",\"left_second\":\"left2\","
            + "\"left_second_direction\":\"drives_backward\",\"right\":\"right\","
            + "\"right_direction\":\"drives_forward\",\"right_second\":\"right2\","
            + "\"right_second_direction\":\"drives_forward\",\"gear_ratio\":20,\"wheel_diameter_m\":0.075,"
            + "\"mass_kg\":15,\"track_width_m\":0.35,\"wheelbase_m\":0.3,\"traction_m_s2\":8}]}";

    static Rig aMecanumWithAnImuAndDeadWheels() {
        return Valid.value(SimRigs.read(A_MECANUM));
    }

    private static RigWorld.DrivetrainReading drivetrainAt(SimRecording.Tick tick) {
        return ((SimRecording.Where.OnARig) tick.where).readings().drivetrains().get(0);
    }

    private List<SimRecording.Tick> reginaldsTeleOpWith(String gamepad, double seconds) {
        SimDriverStation station = new SimDriverStation();
        station.set(1, SimDriverStation.State.fromJson(new Gson().fromJson(gamepad, JsonObject.class)));
        SimRecording recording = new SimRecording("RedTeleOp", SimCatalog.TELEOP);
        SimRunner.record(
                recording,
                SimCatalog.discover().find("RedTeleOp").get().opMode(),
                new SimRig(
                        new SimDriverStation.Placement.OnARig(
                                Valid.value(RigName.of("drive-test")), aMecanumWithAnImuAndDeadWheels()),
                        said::add),
                seconds,
                folder.getRoot().toPath(),
                station,
                SimRunner.Pace.FASTEST);
        assertEquals(said.toString(), SimRunStream.Outcome.done(), recording.outcome());
        return recording.ticks();
    }

    @Test
    public void reginaldsTeleOpDrivesAMecanumRigForwardOnTheLeftStickWithItsMotorsDrawingCurrent() {
        List<SimRecording.Tick> ticks = reginaldsTeleOpWith("{\"left_stick_y\": -1}", 1);

        RigWorld.DrivetrainReading last = drivetrainAt(ticks.get(ticks.size() - 1));
        assertTrue(last.toString(), last.x() > 0.3);
        assertEquals(last.toString(), 0, last.y(), 0.02);
        assertEquals(last.toString(), 0, last.headingDegrees(), 1);
        assertTrue(last.toString(), last.motors().stream().allMatch(motor -> Math.abs(motor.power()) > 0.5));
        RigWorld.DrivetrainReading starting = drivetrainAt(ticks.get(1));
        assertTrue(starting.toString(), starting.motors().stream().allMatch(motor -> Math.abs(motor.amps()) > 1));
        assertTrue(said.toString(), said.stream().noneMatch(line -> line.contains("leftFront")));
        assertTrue(said.toString(), said.stream().noneMatch(line -> line.contains("IMU named imu")));
    }

    @Test
    public void reginaldsTeleOpStrafesAMecanumRigSidewaysWithoutTurning() {
        List<SimRecording.Tick> ticks = reginaldsTeleOpWith("{\"left_stick_x\": -1}", 1);

        RigWorld.DrivetrainReading last = drivetrainAt(ticks.get(ticks.size() - 1));
        assertTrue(last.toString(), last.y() > 0.3);
        assertEquals(last.toString(), 0, last.x(), 0.02);
        assertEquals(last.toString(), 0, last.headingDegrees(), 1);
    }

    @Test
    public void aMecanumRigsImuReadsTheTurnItsDrivetrainMakesAndItsDeadWheelsCountOnTheirPorts() {
        final class TurnsAndReads extends OpMode {
            final List<Double> yaw = new ArrayList<>();
            final List<Integer> parallel = new ArrayList<>();
            IMU imu;
            DcMotorEx[] wheels;
            DcMotorEx rightBack;

            @Override
            public void init() {
                imu = hardwareMap.get(IMU.class, "imu");
                imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP)));
                wheels = new DcMotorEx[] {
                    hardwareMap.get(DcMotorEx.class, "leftFront"),
                    hardwareMap.get(DcMotorEx.class, "leftBack"),
                    hardwareMap.get(DcMotorEx.class, "rightFront"),
                    hardwareMap.get(DcMotorEx.class, "rightBack")
                };
                rightBack = wheels[3];
            }

            @Override
            public void loop() {
                wheels[0].setPower(0.5);
                wheels[1].setPower(-0.5);
                wheels[2].setPower(-0.5);
                wheels[3].setPower(0.5);
                yaw.add(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
                parallel.add(rightBack.getCurrentPosition());
            }
        }
        TurnsAndReads opMode = new TurnsAndReads();

        List<SimRecording.Tick> ticks = run(aMecanumWithAnImuAndDeadWheels(), opMode, 1);

        RigWorld.DrivetrainReading last = drivetrainAt(ticks.get(ticks.size() - 1));
        double read = opMode.yaw.get(opMode.yaw.size() - 1);
        int counted = opMode.parallel.get(opMode.parallel.size() - 1);
        assertTrue(last.toString(), last.headingDegrees() > 20);
        assertEquals(last.headingRadians(), read, 1e-6);
        assertEquals(
                "the parallel wheel 0.25 in right of the centre rolls forward as the robot turns left, and counts down",
                -0.25 * last.headingRadians() / 0.0005433029,
                counted,
                1);
    }

    @Test
    public void aTankRigWithOneSideForwardAndTheOtherBackTurnsOnTheSpot() {
        final class SpinsRight extends OpMode {
            DcMotorEx left;
            DcMotorEx left2;
            DcMotorEx right;
            DcMotorEx right2;

            @Override
            public void init() {
                left = hardwareMap.get(DcMotorEx.class, "left");
                left2 = hardwareMap.get(DcMotorEx.class, "left2");
                right = hardwareMap.get(DcMotorEx.class, "right");
                right2 = hardwareMap.get(DcMotorEx.class, "right2");
                left.setDirection(DcMotor.Direction.REVERSE);
                left2.setDirection(DcMotor.Direction.REVERSE);
            }

            @Override
            public void loop() {
                left.setPower(1);
                left2.setPower(1);
                right.setPower(-1);
                right2.setPower(-1);
            }
        }

        List<SimRecording.Tick> ticks = run(Valid.value(SimRigs.read(A_TANK)), new SpinsRight(), 1);

        RigWorld.DrivetrainReading last = drivetrainAt(ticks.get(ticks.size() - 1));
        assertTrue(last.toString(), last.degreesPerSecond() < -100);
        assertEquals(last.toString(), 0, last.x(), 1e-9);
        assertEquals(last.toString(), 0, last.y(), 1e-9);
    }

    static Rig aLiftWithASwitchAtItsLowerStop() {
        return Valid.value(SimRigs.read(A_LIFT));
    }

    static final class LowersTheLiftUntilItsSwitch extends OpMode {
        DcMotorEx lift;
        TouchSensor liftDown;
        final List<Boolean> pressed = new ArrayList<>();

        @Override
        public void init() {
            lift = hardwareMap.get(DcMotorEx.class, "lift");
            lift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            liftDown = hardwareMap.get(TouchSensor.class, "liftDown");
        }

        @Override
        public void loop() {
            pressed.add(liftDown.isPressed());
            lift.setPower(liftDown.isPressed() ? 0 : -0.5);
        }
    }

    static final class HoldsTheLiftAtNoPower extends OpMode {
        DcMotorEx lift;

        @Override
        public void init() {
            lift = hardwareMap.get(DcMotorEx.class, "lift");
            lift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        @Override
        public void loop() {
            lift.setPower(0);
        }
    }

    private static RigWorld.LiftReading liftAt(SimRecording.Tick tick) {
        return ((SimRecording.Where.OnARig) tick.where).readings().lifts().get(0);
    }

    private static boolean switchPressedAt(SimRecording.Tick tick) {
        return ((SimRecording.Where.OnARig) tick.where)
                .readings()
                .switches()
                .get(0)
                .pressed();
    }

    @Test
    public void aLiftDrivenDownUntilItsLowerSwitchReadsPressedStopsAtTheBottomAsTheSwitchCloses() {
        LowersTheLiftUntilItsSwitch opMode = new LowersTheLiftUntilItsSwitch();

        List<SimRecording.Tick> ticks = run(aLiftWithASwitchAtItsLowerStop(), opMode, 3);

        RigWorld.LiftReading last = liftAt(ticks.get(ticks.size() - 1));
        assertEquals(HardStop.LOWER, last.stop());
        assertEquals(0, last.metres(), 0);
        assertEquals(0, last.power(), 0);
        assertEquals(false, opMode.pressed.get(0));
        assertTrue(opMode.liftDown.isPressed());
        int arrived = -1;
        int closed = -1;
        for (int at = 0; at < ticks.size(); at++) {
            if (arrived < 0 && liftAt(ticks.get(at)).stop() == HardStop.LOWER) {
                arrived = at;
            }
            if (closed < 0 && switchPressedAt(ticks.get(at))) {
                closed = at;
            }
        }
        assertTrue("arrived at tick " + arrived, arrived > 0);
        assertEquals(arrived, closed);
    }

    @Test
    public void aLiftHeldAtNoPowerMidTravelFallsToItsLowerStopUnderGravity() {
        List<SimRecording.Tick> ticks = run(aLiftWithASwitchAtItsLowerStop(), new HoldsTheLiftAtNoPower(), 10);

        RigWorld.LiftReading early = liftAt(ticks.get(5));
        RigWorld.LiftReading last = liftAt(ticks.get(ticks.size() - 1));
        assertTrue(early.metres() + " m", early.metres() < 0.3 && early.metresPerSecond() < 0);
        assertEquals(HardStop.LOWER, last.stop());
        assertTrue(switchPressedAt(ticks.get(ticks.size() - 1)));
    }

    @Test
    public void anArmsUpperSwitchReadsPressedOnlyWhileTheArmIsAtItsUpperStop() {
        Rig rig = Valid.value(SimRigs.read(AN_ARM.replace("START", "-30")
                .replace("\"format\":1", "\"format\":2")
                .replace("\"direction\":\"raises\",", "\"direction\":\"raises\",\"upper_switch\":\"armUp\",")));
        List<Boolean> read = new ArrayList<>();
        OpMode opMode = new OpMode() {
            DcMotorEx arm;
            TouchSensor armUp;

            @Override
            public void init() {
                arm = hardwareMap.get(DcMotorEx.class, "arm");
                armUp = hardwareMap.touchSensor.get("armUp");
            }

            @Override
            public void loop() {
                read.add(armUp.isPressed());
                arm.setPower(time < 2 ? 0.5 : 0);
            }
        };

        List<SimRecording.Tick> ticks = run(rig, opMode, 1.5);

        for (int at = 1; at < ticks.size(); at++) {
            assertEquals("tick " + at, armAt(ticks.get(at)).stop() == HardStop.UPPER, switchPressedAt(ticks.get(at)));
        }
        assertEquals(false, read.get(0));
        assertEquals(true, read.get(read.size() - 1));
        assertEquals(HardStop.UPPER, armAt(ticks.get(ticks.size() - 1)).stop());
    }

    @Test
    public void halfPowerRaisesTheArmToItsUpperStopWhereItsCurrentClimbsToStall() {
        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), new PowersTheArm(0.5), 3);

        RigWorld.ArmReading early = armAt(ticks.get(2));
        RigWorld.ArmReading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(HardStop.NONE, early.stop());
        assertTrue(early.amps() + " A", early.amps() < 4.25);
        assertEquals(HardStop.UPPER, last.stop());
        assertEquals(90, last.degrees(), 1e-9);
        assertEquals(4.25, last.amps(), 1e-9);
        assertEquals(0.5, last.power(), 0);
    }

    @Test
    public void noPowerBelowTheUpperStopLetsTheArmFallToItsLowerStop() {
        List<SimRecording.Tick> ticks = run(rigStartingAt(45), new PowersTheArm(0), 5);

        RigWorld.ArmReading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(HardStop.LOWER, last.stop());
        assertEquals(-30, last.degrees(), 1e-9);
    }

    @Test
    public void theArmsMotorReadsItsShaftAsTheSdkMotorTypeCountsIt() {
        PowersTheArm opMode = new PowersTheArm(0.5);

        run(rigStartingAt(-30), opMode, 3);

        assertEquals(560, opMode.arm.getCurrentPosition());
        assertEquals(
                "REV Robotics UltraPlanetary HD Hex Motor",
                opMode.arm.getMotorType().getName());
    }

    @Test
    public void anArmRunToAPositionMovesThereAndSettlesWithinTwoSecondsBusyUntilItStaysWithinTolerance() {
        RunsTheArmTo opMode = new RunsTheArmTo(300);

        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), opMode, 4);

        assertTrue(opMode.busy.get(0));
        int settled = opMode.busy.lastIndexOf(true) + 1;
        assertTrue(opMode.busy.toString(), settled < 100);
        for (int read : opMode.position.subList(settled, opMode.position.size())) {
            assertEquals(300, read, 5);
        }
        RigWorld.ArmReading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(-30 + 300 * 360.0 / (28 * 60), last.degrees(), 5 * 360.0 / (28 * 60));
        assertEquals(0, last.degreesPerSecond(), 1);
        assertEquals(HardStop.NONE, last.stop());
    }

    @Test
    public void anOpModeSwitchingAMotorToRunToPositionBeforeSettingItsTargetFailsAndTheRunSaysSo() {
        SimRecording recording = new SimRecording("RunsTheArmToNoTarget", SimCatalog.TELEOP);
        SimRig sim = new SimRig(
                new SimDriverStation.Placement.OnARig(Valid.value(RigName.of("arm-test")), rigStartingAt(-30)),
                said::add);

        assertThrows(
                TargetPositionNotSetException.class,
                () -> SimRunner.record(
                        recording,
                        new RunsTheArmToNoTarget(),
                        sim,
                        1,
                        folder.getRoot().toPath(),
                        new SimDriverStation(),
                        SimRunner.Pace.FASTEST));

        assertEquals(
                "failed: com.qualcomm.robotcore.exception.TargetPositionNotSetException: Failed to enable motor."
                        + " You must set a target position before switching to RUN_TO_POSITION mode",
                recording.outcome());
    }

    @Test
    public void anArmRunToAPositionBeyondItsStopStallsThereDrawingStallCurrentAndStaysBusy() {
        RunsTheArmTo opMode = new RunsTheArmTo(3000);

        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), opMode, 5);

        RigWorld.ArmReading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(HardStop.UPPER, last.stop());
        assertEquals(8.5, last.amps(), 1e-9);
        assertEquals(560, opMode.arm.getCurrentPosition());
        assertTrue(opMode.busy.stream().allMatch(busy -> busy));
    }

    @Test
    public void aDeviceTheRigLacksTakesWritesReadsZeroAndIsSaidToBeIdleOnceAndTheRunGoesOn() {
        PowersTheArm opMode = new PowersTheArm(0.5);

        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), opMode, 1);

        assertEquals(51, ticks.size());
        assertTrue(opMode.leftFrontRead.stream().allMatch(read -> read == 0));
        assertEquals(0, opMode.claw.getPosition(), 0);
        List<String> idled = new ArrayList<>();
        for (SimRecording.Tick tick : ticks) {
            idled.addAll(((SimRecording.Where.OnARig) tick.where).idled());
        }
        assertEquals(List.of("DcMotorEx leftFront", "Servo claw"), idled);
        assertEquals(
                List.of(
                        "Idle device: the rig has no DcMotorEx named leftFront, so it takes what is written to it and"
                                + " reads zero",
                        "Idle device: the rig has no Servo named claw, so it takes what is written to it and reads"
                                + " zero"),
                said);
    }

    @Test
    public void reginaldsTeleOpRunsOnARigWithTheDevicesItLacksIdleAndIsNotStopped() {
        SimRecording recording = new SimRecording("RedTeleOp", SimCatalog.TELEOP);
        SimRunner.record(
                recording,
                SimCatalog.discover().find("RedTeleOp").get().opMode(),
                new SimRig(
                        new SimDriverStation.Placement.OnARig(Valid.value(RigName.of("arm-test")), rigStartingAt(-30)),
                        said::add),
                1,
                folder.getRoot().toPath(),
                new SimDriverStation(),
                SimRunner.Pace.FASTEST);

        List<String> idled = new ArrayList<>();
        for (SimRecording.Tick tick : recording.ticks()) {
            idled.addAll(((SimRecording.Where.OnARig) tick.where).idled());
        }
        assertEquals(51, recording.ticks().size());
        assertEquals(said.toString(), SimRunStream.Outcome.done(), recording.outcome());
        assertTrue(idled.toString(), idled.contains("DcMotorEx leftFront"));
        assertEquals(idled.size(), said.size());
    }

    @Test
    public void theRigsBatteryHoldsTwelveVoltsAndItsLoopTakesTwentyMilliseconds() {
        PowersTheArm opMode = new PowersTheArm(0.5);

        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), opMode, 1);

        assertTrue(opMode.volts.stream().allMatch(volts -> volts == 12));
        assertEquals(0.02, ticks.get(1).seconds - ticks.get(0).seconds, 1e-12);
        assertEquals(1.0, ticks.get(ticks.size() - 1).seconds, 1e-9);
    }
}
