package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.acmerobotics.roadrunner.Pose2d;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.framework.tools.FlywheelStep;
import org.firstinspires.ftc.teamcode.fakes.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.firstinspires.ftc.teamcode.simcore.Written;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class FlywheelStepTest {
    private static final String HEADER =
            "seconds,front_ticks_per_second,back_ticks_per_second,front_amps,back_amps,battery_volts,"
                    + "target_ticks_per_second";
    private static final double EVERY_PHASE_RUN_TO_ITS_LIMIT = 41;

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private FlywheelStep ranFor(double seconds, File saveTo) {
        SimRobot sim = new SimRobot(RobotDescription.reginalds(), SimNoise.NONE);
        sim.setPose(new Pose2d(0, 0, 0));
        FlywheelStep opMode = new FlywheelStep(sim::nanoTime, () -> saveTo);
        SimRunner.record(
                new SimRecording("FlywheelStep"),
                opMode,
                sim,
                seconds,
                folder.getRoot().toPath(),
                new SimDriverStation(),
                SimRunner.Pace.FASTEST);
        return opMode;
    }

    private static File only(File saved, String extension) {
        File[] found = saved.listFiles((dir, name) -> name.endsWith(extension));
        assertTrue("one " + extension + " file in " + saved, found != null && found.length == 1);
        return found[0];
    }

    private static double[] row(String line) {
        return Arrays.stream(line.split(",")).mapToDouble(Double::parseDouble).toArray();
    }

    private static List<double[]> rows(File saved) throws IOException {
        return Files.readAllLines(only(saved, ".csv").toPath()).stream()
                .skip(1)
                .map(FlywheelStepTest::row)
                .toList();
    }

    private static List<double[]> targeting(List<double[]> rows, double ticksPerSecond) {
        return rows.stream().filter(row -> row[6] == ticksPerSecond).toList();
    }

    @Test
    public void itRecordsBothWheelsFromRestToTheirSpeedForTenSeconds() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, saved);

        assertEquals(HEADER, Files.readAllLines(only(saved, ".csv").toPath()).get(0));
        List<double[]> stepping = targeting(rows(saved), 1200);
        double[] first = stepping.get(0);
        double[] last = stepping.get(stepping.size() - 1);
        assertEquals(0, first[0], 0.05);
        assertEquals(0, first[1], 50);
        assertEquals(0, first[2], 50);
        assertEquals(10, last[0], 0.05);
        assertEquals(1200, Math.abs(last[1]), 60);
        assertEquals(1200, Math.abs(last[2]), 60);
        assertEquals(SimDevices.BATTERY_VOLTS, last[5], 2);
        assertTrue("a row each loop: " + stepping.size(), stepping.size() > 400);
    }

    @Test
    public void onceTheyHaveCoastedToRestItStepsBothWheelsTo1800ForTenSeconds() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, saved);

        List<double[]> stepping = targeting(rows(saved), 1800);
        double[] first = stepping.get(0);
        double[] last = stepping.get(stepping.size() - 1);
        assertEquals(0, first[1], 0);
        assertEquals(0, first[2], 0);
        assertEquals(10, last[0] - first[0], 0.05);
        assertEquals(1800, Math.abs(last[1]), 60);
        assertEquals(1800, Math.abs(last[2]), 60);
    }

    @Test
    public void afterItsStepItRecordsBothWheelsCoastingUnpoweredUntilTheyStop() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, saved);

        List<double[]> coasting = rows(saved).stream()
                .dropWhile(row -> row[6] != 0)
                .takeWhile(row -> row[6] == 0)
                .toList();

        assertTrue("rows while coasting: " + coasting.size(), coasting.size() > 20);
        assertEquals(1200, Math.abs(coasting.get(0)[1]), 100);
        assertEquals(1200, Math.abs(coasting.get(0)[2]), 100);
        double[] last = coasting.get(coasting.size() - 1);
        assertEquals(0, last[1], 0);
        assertEquals(0, last[2], 0);
        assertTrue("it stops coasting once both wheels rest, at " + last[0], last[0] < 15);
        assertTrue("the coast began at the end of the step: " + coasting.get(0)[0], coasting.get(0)[0] < 10.1);
    }

    @Test
    public void itLeavesBothWheelsUnpoweredOnceTheRecordingIsDone() throws IOException {
        FlywheelStep opMode = ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, folder.newFolder("data"));

        assertEquals(
                new Written.Powered(0),
                opMode.hardwareMap.get(FakeDcMotorEx.class, "flywheelFront").written());
        assertEquals(
                new Written.Powered(0),
                opMode.hardwareMap.get(FakeDcMotorEx.class, "flywheelBack").written());
    }

    @Test
    public void itSavesNothingWhileTheRecordingIsStillRunning() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(15, saved);

        assertEquals(List.of(), Arrays.asList(saved.list()));
    }

    @Test
    public void aRecordingStoppedEarlyIsSavedWithWhatItHolds() throws IOException {
        File saved = folder.newFolder("data");
        FlywheelStep opMode = ranFor(5, saved);

        opMode.stop();

        List<String> lines = Files.readAllLines(only(saved, ".csv").toPath());
        assertEquals(HEADER, lines.get(0));
        assertEquals(5, row(lines.get(lines.size() - 1))[0], 0.05);
        assertEquals(
                new Written.Powered(0),
                opMode.hardwareMap.get(FakeDcMotorEx.class, "flywheelFront").written());
    }

    @Test
    public void itsSummaryNamesThePlanAndTheGainsEachMotorDeclares() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, saved);

        List<String> summary = Files.readAllLines(only(saved, ".txt").toPath());

        assertTrue(
                String.join("\n", summary),
                summary.contains("plan: step to 1200 ticks/s (2571 rpm) for 10 s, then coast unpowered until at rest,"
                        + " for at most 10 s, then step to 1800 ticks/s (3857 rpm) for 10 s, then coast unpowered"
                        + " until at rest, for at most 10 s"));
        assertTrue(
                String.join("\n", summary),
                summary.contains("flywheelFront RUN_USING_ENCODER PIDF: p=0.0 i=0.0 d=0.0 f=0.0 algorithm=PIDF"));
        assertTrue(
                String.join("\n", summary),
                summary.contains("flywheelBack RUN_USING_ENCODER PIDF: p=0.0 i=0.0 d=0.0 f=0.0 algorithm=PIDF"));
        assertTrue(
                String.join("\n", summary),
                summary.stream().anyMatch(line -> line.startsWith("battery volts at start: ")));
    }

    @Test
    public void itsSummaryNamesWhenEachWheelCameToRestInEachCoast() throws IOException {
        File saved = folder.newFolder("data");
        ranFor(EVERY_PHASE_RUN_TO_ITS_LIMIT, saved);

        List<String> summary = Files.readAllLines(only(saved, ".txt").toPath());

        for (int phase : List.of(2, 4)) {
            int heading = indexOfFirstStarting(summary, "phase " + phase + ", coast unpowered");
            assertTrue(String.join("\n", summary), heading >= 0);
            assertTrue(
                    String.join("\n", summary),
                    summary.get(heading + 1)
                            .matches("flywheelFront coasted from \\d+ ticks/s to rest at \\d\\.\\d\\d s"));
            assertTrue(
                    String.join("\n", summary),
                    summary.get(heading + 2)
                            .matches("flywheelBack coasted from \\d+ ticks/s to rest at \\d\\.\\d\\d s"));
        }
    }

    private static int indexOfFirstStarting(List<String> lines, String start) {
        for (int i = 0; i < lines.size(); i++) {
            if (lines.get(i).startsWith(start)) {
                return i;
            }
        }
        return -1;
    }
}
