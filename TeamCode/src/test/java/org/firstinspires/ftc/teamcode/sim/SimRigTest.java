package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.simcore.ArmStop;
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

    private static RigWorld.Reading armAt(SimRecording.Tick tick) {
        return ((SimRecording.Where.OnARig) tick.where).arms().get(0);
    }

    @Test
    public void halfPowerRaisesTheArmToItsUpperStopWhereItsCurrentClimbsToStall() {
        List<SimRecording.Tick> ticks = run(rigStartingAt(-30), new PowersTheArm(0.5), 3);

        RigWorld.Reading early = armAt(ticks.get(2));
        RigWorld.Reading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(ArmStop.NONE, early.stop());
        assertTrue(early.amps() + " A", early.amps() < 4.25);
        assertEquals(ArmStop.UPPER, last.stop());
        assertEquals(90, last.degrees(), 1e-9);
        assertEquals(4.25, last.amps(), 1e-9);
        assertEquals(0.5, last.power(), 0);
    }

    @Test
    public void noPowerBelowTheUpperStopLetsTheArmFallToItsLowerStop() {
        List<SimRecording.Tick> ticks = run(rigStartingAt(45), new PowersTheArm(0), 5);

        RigWorld.Reading last = armAt(ticks.get(ticks.size() - 1));
        assertEquals(ArmStop.LOWER, last.stop());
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
