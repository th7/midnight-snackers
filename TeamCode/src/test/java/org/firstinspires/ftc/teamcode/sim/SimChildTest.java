package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.acmerobotics.roadrunner.Pose2d;
import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.fakes.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.sim.TestAutos.ChattyAuto;
import org.firstinspires.ftc.teamcode.sim.TestAutos.ThreeLoopAuto;
import org.firstinspires.ftc.teamcode.sim.TestTeleOps.ArmHalfUpTeleOp;
import org.firstinspires.ftc.teamcode.sim.TestTeleOps.StickTeleOp;
import org.firstinspires.ftc.teamcode.simcore.Constant;
import org.firstinspires.ftc.teamcode.simcore.Constants;
import org.firstinspires.ftc.teamcode.simcore.Noise;
import org.firstinspires.ftc.teamcode.simcore.Overrides;
import org.firstinspires.ftc.teamcode.simcore.RigName;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SimChildTest {
    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private static final class Output {
        final List<String> stdout = new ArrayList<>();
        final String stderr;
        final int exitCode;

        Output(List<String> stdout, String stderr, int exitCode) {
            this.stdout.addAll(stdout);
            this.stderr = stderr;
            this.exitCode = exitCode;
        }
    }

    private static Output run(Process child) throws IOException, InterruptedException {
        List<String> stdout = new ArrayList<>();
        StringBuilder stderr = new StringBuilder();
        Thread errReader = new Thread(() -> {
            try (BufferedReader err =
                    new BufferedReader(new InputStreamReader(child.getErrorStream(), StandardCharsets.UTF_8))) {
                for (String line = err.readLine(); line != null; line = err.readLine()) {
                    synchronized (stderr) {
                        stderr.append(line).append('\n');
                    }
                }
            } catch (IOException ignored) {
            }
        });
        errReader.start();
        try (BufferedReader out =
                new BufferedReader(new InputStreamReader(child.getInputStream(), StandardCharsets.UTF_8))) {
            for (String line = out.readLine(); line != null; line = out.readLine()) {
                stdout.add(line);
            }
        }
        assertTrue("child did not exit", child.waitFor(20, TimeUnit.SECONDS));
        errReader.join(5000);
        synchronized (stderr) {
            return new Output(stdout, stderr.toString(), child.exitValue());
        }
    }

    private static final Pose2d ORIGIN = new Pose2d(0, 0, 0);

    private static Process placed(Process child, Pose2d start) throws IOException {
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write(new Gson().toJson(SimDriverStation.startLine(start)) + "\n");
        in.flush();
        return child;
    }

    @Test
    public void aChildOverAProjectRunsOnThatProjectAndTheLibrariesAlone() throws Exception {
        Path empty = folder.getRoot().toPath().resolve("empty");
        Files.createDirectories(empty);

        Output output = run(JvmChild.launch(empty, "--list"));

        assertNotEquals("this server's own SimChild must not stand in for the project's", 0, output.exitCode);
        assertTrue(output.stderr, output.stderr.contains(SimChild.class.getName()));
    }

    @Test
    public void listPrintsTheOpModesOfTheSourcesItIsGivenAsOneJsonLine() throws Exception {
        Output output = run(
                JvmChild.launchOnThisClasspath("--list", ThreeLoopAuto.class.getName(), StickTeleOp.class.getName()));

        assertEquals(output.stderr, 0, output.exitCode);
        assertEquals(output.stdout.toString(), 2, output.stdout.size());
        assertEquals("the child says its protocol before anything else", SimRunStream.hello(), output.stdout.get(0));
        SimCatalog catalog =
                SimCatalog.fromJson(new Gson().fromJson(output.stdout.get(1), com.google.gson.JsonArray.class));
        assertEquals(
                ThreeLoopAuto.class.getName(), catalog.find("Count to three").get().where);
        assertEquals("auto", catalog.find("Count to three").get().kind);
        assertEquals("teleop", catalog.find("Stick").get().kind);
        assertEquals(2, catalog.entries().size());
    }

    @Test
    public void listWithNoSourcesPrintsWhatDiscoveryFindsInReginaldsPackage() throws Exception {
        Output output = run(JvmChild.launchOnThisClasspath("--list"));

        assertEquals(output.stderr, 0, output.exitCode);
        assertEquals(output.stdout.toString(), 2, output.stdout.size());
        assertEquals(SimRunStream.hello(), output.stdout.get(0));
        SimCatalog listed =
                SimCatalog.fromJson(new Gson().fromJson(output.stdout.get(1), com.google.gson.JsonArray.class));
        assertEquals(SimCatalog.fromJson(SimCatalog.discover().toJson()).toJson(), listed.toJson());
    }

    @Test
    public void aTeleOpRunTakesTheDriverStationFromStdinAndStopEndsIt() throws Exception {
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Stick", "30", folder.getRoot().toString(), StickTeleOp.class.getName());
        Thread drain = new Thread(() -> {
            try {
                child.getErrorStream().transferTo(java.io.OutputStream.nullOutputStream());
            } catch (IOException ignored) {
            }
        });
        drain.start();
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        BufferedReader out = new BufferedReader(new InputStreamReader(child.getInputStream(), StandardCharsets.UTF_8));
        Gson gson = new Gson();

        in.write("{\"gamepad\": 1, \"state\": {\"left_stick_y\": -1}}\n");
        in.write(gson.toJson(SimDriverStation.startLine(ORIGIN)) + "\n");
        in.flush();
        assertEquals(SimRunStream.hello(), out.readLine());
        String first = out.readLine();
        assertTrue(
                String.valueOf(first),
                first != null && gson.fromJson(first, JsonObject.class).has("started"));
        long deadline = System.nanoTime() + 20_000_000_000L;
        boolean sawTheStick = false;
        JsonObject tick;
        do {
            String line = out.readLine();
            assertTrue("the child ended before it drove anywhere", line != null);
            tick = gson.fromJson(line, JsonObject.class);
            assertFalse(tick.toString(), tick.has("outcome"));
            if (tick.has("gamepads") && tick.getAsJsonObject("gamepads").has("1")) {
                sawTheStick |= tick.getAsJsonObject("gamepads")
                                .getAsJsonObject("1")
                                .get("left_stick_y")
                                .getAsDouble()
                        == -1;
            }
            assertTrue("never drove forward", System.nanoTime() < deadline);
        } while (tick.get("x").getAsDouble() < 6);
        assertTrue("the ticks carry the driver's inputs", sawTheStick);

        in.write("{\"stop\": true}\n");
        in.flush();
        String last = null;
        for (String line = out.readLine(); line != null; line = out.readLine()) {
            last = line;
        }
        assertTrue("child did not exit", child.waitFor(20, TimeUnit.SECONDS));
        drain.join(5000);
        assertEquals(0, child.exitValue());
        assertEquals(
                "stopped", gson.fromJson(last, JsonObject.class).get("outcome").getAsString());
        assertTrue(Files.isRegularFile(folder.getRoot().toPath().resolve("Stick.html")));
    }

    @Test
    public void aRunPlacedOnARigTurnsItsArmToItsUpperStopIdlesWhatTheRigLacksAndRunsToItsEnd() throws Exception {
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Arm half up", "3", folder.getRoot().toString(), ArmHalfUpTeleOp.class.getName());
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write(new Gson()
                        .toJson(SimDriverStation.startLine(new SimDriverStation.Placement.OnARig(
                                Valid.value(RigName.of("arm-test")), SimRigTest.stiffStartingAt(-30))))
                + "\n");
        in.flush();

        Output output = run(child);

        assertEquals(output.stderr, 0, output.exitCode);
        assertTrue(output.stderr, output.stderr.contains("Rig: arm-test"));
        Gson gson = new Gson();
        List<JsonObject> ticks = new ArrayList<>();
        for (String line : output.stdout) {
            JsonObject json = gson.fromJson(line, JsonObject.class);
            if (json.has("rig")) {
                ticks.add(json);
            }
        }
        JsonObject last = ticks.get(ticks.size() - 1);
        JsonObject arm =
                last.getAsJsonObject("rig").getAsJsonArray("arms").get(0).getAsJsonObject();
        assertEquals("upper", arm.get("stop").getAsString());
        assertEquals(4.25, arm.get("amps").getAsDouble(), 0);
        assertEquals(
                "done",
                gson.fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class)
                        .get("outcome")
                        .getAsString());
        assertTrue(
                output.stderr,
                output.stderr.contains("Idle device: the rig has no DcMotorEx named leftFront, so it takes what is"
                        + " written to it and reads zero"));
        assertEquals(
                "[\"DcMotorEx leftFront\"]",
                ticks.get(0).getAsJsonObject("rig").getAsJsonArray("idled").toString());
    }

    @Test
    public void aRunOnARigOnASeedSaysTheSeedAndTheRigItDrewAndSendsTheBatteryAndLoopInItsTicks() throws Exception {
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Arm half up", "1", folder.getRoot().toString(), ArmHalfUpTeleOp.class.getName());
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write(new Gson()
                        .toJson(SimDriverStation.startLine(new SimDriverStation.Placement.OnARig(
                                Valid.value(RigName.of("arm-test")), SimRigTest.rigStartingAt(-30), 7L)))
                + "\n");
        in.flush();

        Output output = run(child);

        assertEquals(output.stderr, 0, output.exitCode);
        assertTrue(output.stderr, output.stderr.contains("Rig: arm-test"));
        assertTrue(output.stderr, output.stderr.contains("Rig drawn: seed 7: arm torque x"));
        Gson gson = new Gson();
        List<Double> volts = new ArrayList<>();
        java.util.Set<Double> loops = new java.util.HashSet<>();
        for (String line : output.stdout) {
            JsonObject json = gson.fromJson(line, JsonObject.class);
            if (json.has("rig")) {
                volts.add(json.getAsJsonObject("rig").get("volts").getAsDouble());
                loops.add(json.getAsJsonObject("rig").get("loopS").getAsDouble());
            }
        }
        assertTrue(volts.toString(), volts.get(0) >= 12 && volts.get(0) <= 13.8);
        assertTrue(volts.toString(), java.util.Collections.min(volts) < volts.get(0));
        assertTrue(loops.toString(), loops.size() > 5);
    }

    @Test
    public void aLineTheChildCannotReadEndsTheRunWithThatAsItsOutcome() throws Exception {
        Process child = placed(
                JvmChild.launchOnThisClasspath(
                        "--run", "Stick", "30", folder.getRoot().toString(), StickTeleOp.class.getName()),
                ORIGIN);
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write("{\"gamepad\": 1, \"state\": {\"corss\": true}}\n");
        in.flush();

        Output output = run(child);

        JsonObject last = new Gson().fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class);
        assertTrue(last.toString(), last.get("outcome").getAsString().contains("corss"));
    }

    @Test
    public void runStreamsATickPerLoopAndThenTheOutcome() throws Exception {
        Output output = run(placed(
                JvmChild.launchOnThisClasspath(
                        "--run", "Count to three", "2", folder.getRoot().toString(), ThreeLoopAuto.class.getName()),
                ORIGIN));

        assertEquals(output.stderr, 0, output.exitCode);
        assertEquals(output.stdout.toString(), 6, output.stdout.size());
        assertEquals(SimRunStream.hello(), output.stdout.get(0));
        Gson gson = new Gson();
        assertTrue(
                "the child says when the op mode starts, so its own startup is not the run's time",
                gson.fromJson(output.stdout.get(1), JsonObject.class)
                        .get("started")
                        .getAsBoolean());
        for (int i = 2; i < 5; i++) {
            JsonObject tick = gson.fromJson(output.stdout.get(i), JsonObject.class);
            assertTrue(tick.toString(), tick.has("t") && tick.has("x") && tick.has("step") && tick.has("packets"));
        }
        JsonObject last = gson.fromJson(output.stdout.get(5), JsonObject.class);
        assertEquals("done", last.get("outcome").getAsString());
        assertTrue(Files.isRegularFile(folder.getRoot().toPath().resolve("Count to three.html")));
    }

    @Test
    public void whatTheOpModePrintsGoesToStderrNotTheStream() throws Exception {
        Output output = run(placed(
                JvmChild.launchOnThisClasspath(
                        "--run", "Chatty", "2", folder.getRoot().toString(), ChattyAuto.class.getName()),
                ORIGIN));

        assertEquals(output.stderr, 0, output.exitCode);
        assertTrue(output.stderr, output.stderr.contains("hello from the op mode"));
        Gson gson = new Gson();
        for (String line : output.stdout) {
            gson.fromJson(line, JsonObject.class);
        }
        assertFalse(output.stdout.toString(), output.stdout.toString().contains("hello from"));
        assertEquals(
                "done",
                gson.fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class)
                        .get("outcome")
                        .getAsString());
    }

    @Test
    public void aRunGivenNoLimitGoesOnUntilItsPlanIsDone() throws Exception {
        Output output = run(placed(
                JvmChild.launchOnThisClasspath(
                        "--run",
                        "Count to three",
                        String.valueOf(Double.POSITIVE_INFINITY),
                        folder.getRoot().toString(),
                        ThreeLoopAuto.class.getName()),
                ORIGIN));

        assertEquals(output.stderr, 0, output.exitCode);
        JsonObject last = new Gson().fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class);
        assertEquals(
                "free play's no limit is read as none, not refused",
                "done",
                last.get("outcome").getAsString());
    }

    @Test
    public void aTimedOutRunStillReportsItsOutcome() throws Exception {
        Output output = run(placed(
                JvmChild.launchOnThisClasspath(
                        "--run",
                        "Never done",
                        "0.3",
                        folder.getRoot().toString(),
                        TestAutos.NeverDoneAuto.class.getName()),
                ORIGIN));

        JsonObject last = new Gson().fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class);
        assertTrue(last.toString(), last.get("outcome").getAsString().startsWith("timed out"));
    }

    @Test
    public void theRunStartsWhereTheRobotWasPlaced() throws Exception {
        Pose2d start = new Pose2d(-60, 1000, Math.PI / 2);

        Output output = run(placed(
                JvmChild.launchOnThisClasspath(
                        "--run", "Count to three", "2", folder.getRoot().toString(), ThreeLoopAuto.class.getName()),
                start));

        assertEquals(output.stderr, 0, output.exitCode);
        JsonObject first = new Gson().fromJson(output.stdout.get(2), JsonObject.class);
        assertEquals(-60, first.get("x").getAsDouble(), 0.001);
        assertEquals(
                "placed against the wall, not beyond it",
                SimPlacement.FIELD_SIZE_IN / 2 - SimPlacement.ROBOT_SIZE_IN / 2,
                first.get("y").getAsDouble(),
                0.001);
        assertEquals(Math.PI / 2, first.get("heading").getAsDouble(), 0.001);
    }

    @Test
    public void aSeedOnTheStartLineRunsTheRobotDrawnFromIt() throws Exception {
        Pose2d start = new Pose2d(-60, 12, 0);
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Count to three", "2", folder.getRoot().toString(), ThreeLoopAuto.class.getName());
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write(new Gson().toJson(SimDriverStation.startLine(start, 7L, RobotDescription.reginalds())) + "\n");
        in.flush();

        Output output = run(child);

        assertEquals(output.stderr, 0, output.exitCode);
        JsonObject first = new Gson().fromJson(output.stdout.get(2), JsonObject.class);
        double dx = first.get("x").getAsDouble() + 60, dy = first.get("y").getAsDouble() - 12;
        assertTrue("set down near the pose: " + first, Math.hypot(dx, dy) > 0.01 && Math.hypot(dx, dy) < 3);
        assertTrue(output.stderr, output.stderr.contains(SimNoise.described(Noise.seeded(7, Constants.defaults()))));
        assertTrue(output.stderr, output.stderr.contains("Robot description: as built"));
    }

    @Test
    public void theConstantsOnTheStartLineAreWhatTheRobotIsDrawnFromAndTheLogSaysSo() throws Exception {
        Constants grippier = Valid.value(Constants.of(java.util.Map.of(
                Constant.LEAST_TRACTION_G, 0.9,
                Constant.MOST_TRACTION_G, 0.9,
                Constant.DRAIN_VOLTS_PER_SECOND, 0.05)));
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Count to three", "2", folder.getRoot().toString(), ThreeLoopAuto.class.getName());
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write(new Gson()
                        .toJson(SimDriverStation.startLine(
                                new Pose2d(-60, 12, 0),
                                7L,
                                RobotDescription.reginalds().with(grippier)))
                + "\n");
        in.flush();

        Output output = run(child);

        assertEquals(output.stderr, 0, output.exitCode);
        assertTrue(output.stderr, output.stderr.contains(SimNoise.described(Noise.seeded(7, grippier))));
        assertTrue(output.stderr, output.stderr.contains("traction 0.90 g"));
        assertTrue(
                output.stderr,
                output.stderr.contains("Robot description: "
                        + SimDescription.described(RobotDescription.reginalds().with(grippier))));
    }

    @Test
    public void theConstantsOnTheStartLineMakeTheRobotEvenWithoutASeed() {
        Constants heavyFooted = Valid.value(Constants.of(java.util.Map.of(Constant.DRIVE_KV_VOLT_SECONDS_PER_IN, 1.0)));

        double asBuilt = aheadInASecond(SimChild.robotFor(null, RobotDescription.reginalds()));
        double slower = aheadInASecond(
                SimChild.robotFor(null, RobotDescription.reginalds().with(heavyFooted)));

        assertTrue(asBuilt + " in as built, " + slower + " in with kV 1 V per in/s", slower < asBuilt / 2);
    }

    @Test
    public void aStartLineThatRenamesTheIntakeMakesTheChildsRobotWithTheIntakeUnderItsNewName() {
        RobotDescription renamed = Valid.value(Overrides.asked(
                        RobotDescription.reginalds(),
                        java.util.List.of(
                                new Overrides.Kept.Known(new Overrides.Edit.Renamed("intake", "intakeMotor")))))
                .description();
        SimDriverStation station = new SimDriverStation();
        station.accept(SimDriverStation.startLine(ORIGIN, null, renamed));

        SimRobot sim = SimChild.robotFor(null, station.description());
        com.qualcomm.robotcore.eventloop.opmode.OpMode robotCode =
                new com.qualcomm.robotcore.eventloop.opmode.OpMode() {
                    @Override
                    public void init() {}

                    @Override
                    public void loop() {}
                };
        sim.wire(robotCode);

        assertSame(sim.intake, robotCode.hardwareMap.get(DcMotorEx.class, "intakeMotor"));
    }

    private static double aheadInASecond(SimRobot sim) {
        for (FakeDcMotorEx wheel : new FakeDcMotorEx[] {sim.leftFront, sim.rightFront, sim.leftBack, sim.rightBack}) {
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            wheel.setPower(1);
        }
        sim.leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        sim.rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        sim.setPose(new Pose2d(-60, 0, 0));
        sim.step(1);
        return sim.pose().position.x + 60;
    }

    @Test
    public void stopBeforePlacementEndsTheRunStopped() throws Exception {
        Process child = JvmChild.launchOnThisClasspath(
                "--run", "Count to three", "2", folder.getRoot().toString(), ThreeLoopAuto.class.getName());
        Writer in = new OutputStreamWriter(child.getOutputStream(), StandardCharsets.UTF_8);
        in.write("{\"stop\": true}\n");
        in.flush();

        Output output = run(child);

        assertEquals(output.stderr, 0, output.exitCode);
        assertEquals(output.stdout.toString(), 2, output.stdout.size());
        assertEquals(SimRunStream.hello(), output.stdout.get(0));
        assertEquals(
                "stopped",
                new Gson()
                        .fromJson(output.stdout.get(1), JsonObject.class)
                        .get("outcome")
                        .getAsString());
    }

    @Test
    public void anUnknownOpModeIsAnOutcomeToo() throws Exception {
        Output output = run(JvmChild.launchOnThisClasspath(
                "--run", "org.example.Nope", "1", folder.getRoot().toString()));

        JsonObject last = new Gson().fromJson(output.stdout.get(output.stdout.size() - 1), JsonObject.class);
        assertTrue(last.toString(), last.get("outcome").getAsString().contains("org.example.Nope"));
    }
}
