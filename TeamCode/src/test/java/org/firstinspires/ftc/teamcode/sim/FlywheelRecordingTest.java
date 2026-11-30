package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.simcore.Encoder;
import org.firstinspires.ftc.teamcode.simcore.Noise;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class FlywheelRecordingTest {
    private static final List<String> REGINALDS_FRONT_WHEEL_ALONE = List.of(
            "flywheel-step/flywheel-step-20261129-172112.csv", "flywheel-step/flywheel-step-20261129-172147.csv");
    private static final double TICKS_PER_SECOND = 1200;
    private static final double RECORDED_SECONDS = 10;
    private static final double TOLERANCE_TICKS_PER_SECOND = 3 * Encoder.HUB_VELOCITY_STEP_TICKS_PER_S;
    private static final double DRAWING_AMPS = 0.5;

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private record Sample(double seconds, double ticksPerSecond) {}

    private record Recording(String name, double startVolts, List<Sample> fromFirstDraw) {}

    private static final class StepsOneWheel extends OpMode {
        private final String name;
        private final DcMotorSimple.Direction direction;
        private final SimRobot sim;
        private final List<Sample> samples = new ArrayList<>();
        private DcMotorEx wheel;
        private long startedAt = -1;

        StepsOneWheel(String name, DcMotorSimple.Direction direction, SimRobot sim) {
            this.name = name;
            this.direction = direction;
            this.sim = sim;
        }

        @Override
        public void init() {
            wheel = hardwareMap.get(DcMotorEx.class, name);
            wheel.setDirection(direction);
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        @Override
        public void loop() {
            if (startedAt < 0) {
                startedAt = sim.nanoTime();
            }
            wheel.setVelocity(TICKS_PER_SECOND);
            samples.add(new Sample((sim.nanoTime() - startedAt) / 1e9, Math.abs(wheel.getVelocity())));
        }
    }

    private static Recording recorded(String name) throws IOException {
        try (InputStream in = FlywheelRecordingTest.class.getResourceAsStream(name)) {
            assertTrue("the recording " + name + " is kept beside this test", in != null);
            List<String> lines = new BufferedReader(new InputStreamReader(in, StandardCharsets.UTF_8))
                    .lines()
                    .skip(1)
                    .toList();
            List<Sample> fromFirstDraw = new ArrayList<>();
            double startVolts = Double.parseDouble(lines.get(0).split(",")[5]);
            double firstDraw = -1;
            for (String line : lines) {
                String[] row = line.split(",");
                double seconds = Double.parseDouble(row[0]);
                if (firstDraw < 0 && Double.parseDouble(row[3]) > DRAWING_AMPS) {
                    firstDraw = seconds;
                }
                if (firstDraw >= 0) {
                    fromFirstDraw.add(new Sample(seconds - firstDraw, Math.abs(Double.parseDouble(row[1]))));
                }
            }
            return new Recording(name, startVolts, fromFirstDraw);
        }
    }

    private List<Sample> simulated(String wheel, DcMotorSimple.Direction direction, double volts) {
        Noise noise = Noise.exact(
                Valid.value(Noise.Battery.of(volts, 0, 0)), Valid.value(Noise.Loop.of(SimRunner.LOOP_SECONDS, 0, 0)));
        SimRobot sim = new SimRobot(RobotDescription.reginalds(), noise);
        sim.setPose(new Pose2d(0, 0, 0));
        StepsOneWheel opMode = new StepsOneWheel(wheel, direction, sim);
        SimRunner.record(
                new SimRecording("StepsOneWheel"),
                opMode,
                sim,
                RECORDED_SECONDS + 0.5,
                folder.getRoot().toPath(),
                new SimDriverStation(),
                SimRunner.Pace.FASTEST);
        return opMode.samples;
    }

    private static double at(List<Sample> samples, double seconds) {
        for (int i = 1; i < samples.size(); i++) {
            Sample before = samples.get(i - 1), after = samples.get(i);
            if (after.seconds() >= seconds) {
                double along = (seconds - before.seconds()) / (after.seconds() - before.seconds());
                return before.ticksPerSecond() + along * (after.ticksPerSecond() - before.ticksPerSecond());
            }
        }
        throw new AssertionError("the simulation ran no further than "
                + samples.get(samples.size() - 1).seconds() + " s, short of " + seconds + " s");
    }

    private void tracksReginaldsFrontWheel(String wheel, DcMotorSimple.Direction direction) throws IOException {
        for (String name : REGINALDS_FRONT_WHEEL_ALONE) {
            Recording recording = recorded(name);
            List<Sample> simulated = simulated(wheel, direction, recording.startVolts());
            List<String> strayed = new ArrayList<>();
            for (Sample real : recording.fromFirstDraw()) {
                double sim = at(simulated, real.seconds());
                if (Math.abs(sim - real.ticksPerSecond()) > TOLERANCE_TICKS_PER_SECOND) {
                    strayed.add(String.format(
                            Locale.US,
                            "%.2f s: real %.0f, simulated %.0f",
                            real.seconds(),
                            real.ticksPerSecond(),
                            sim));
                }
            }
            assertTrue(
                    wheel + " strays more than " + TOLERANCE_TICKS_PER_SECOND + " ticks/s from " + recording.name()
                            + ", timed from when the real motor first drew current, at " + strayed.size() + " of "
                            + recording.fromFirstDraw().size() + " samples: "
                            + String.join("; ", strayed.subList(0, Math.min(8, strayed.size()))),
                    strayed.isEmpty());
        }
    }

    @Test
    public void theFrontWheelAloneSpinsUpFromRestAsReginaldsDid() throws IOException {
        tracksReginaldsFrontWheel("flywheelFront", DcMotorSimple.Direction.REVERSE);
    }

    @Test
    public void theBackWheelAloneSpinsUpFromRestAsReginaldsFrontWheelDid() throws IOException {
        tracksReginaldsFrontWheel("flywheelBack", DcMotorSimple.Direction.FORWARD);
    }
}
