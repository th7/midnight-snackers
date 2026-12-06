package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.firstinspires.ftc.teamcode.sim.TestTeleOps.ArmHalfUpTeleOp;
import org.firstinspires.ftc.teamcode.sim.TestTeleOps.ArmLetGoTeleOp;
import org.firstinspires.ftc.teamcode.sim.TestTeleOps.ArmToThreeHundredTeleOp;
import org.firstinspires.ftc.teamcode.simcore.RigName;
import org.junit.After;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SimRigRunPageTest {
    private static final Path BROWSER_CHECKS = Paths.get("..", "tools", "browser");
    private static final Path THE_CHECK = BROWSER_CHECKS.resolve("rig-run.mjs");
    static final String SEEDED = "{\"seed\":7}";
    private static final Path WHAT_THE_RUN_IS_ANSWERED = BROWSER_CHECKS.resolve("rig-run-answers.json");
    private static final Pattern RECORDING =
            Pattern.compile("<script id=\"recording\" type=\"application/json\">(.*?)</script>", Pattern.DOTALL);
    private static final double SECONDS = 3;
    private static final String STRAFING_LEFT = "{\"left_stick_x\":-1}";

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private SimBench bench;

    @After
    public void stopTheBench() {
        if (bench != null) {
            bench.stop();
        }
    }

    private static SimDriverStation.Placement.OnARig armTestStartingAt(double degrees) {
        return new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.stiffStartingAt(degrees));
    }

    private static SimDriverStation.Placement.OnARig aLiftWithASwitchAtItsLowerStop() {
        return new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.aLiftWithASwitchAtItsLowerStop());
    }

    private static SimDriverStation.Placement.OnARig aRollerAWristAndASpinner() {
        return new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.aStiffRollerAWristAndASpinner());
    }

    private SimRecording ranOnARig(String name, OpMode opMode, SimDriverStation.Placement.OnARig placed) {
        return ranOnARig(name, opMode, placed, new SimDriverStation());
    }

    private SimRecording ranOnARig(
            String name, OpMode opMode, SimDriverStation.Placement.OnARig placed, SimDriverStation station) {
        SimRecording recording = new SimRecording(name, SimCatalog.TELEOP);
        SimRunner.record(
                recording,
                opMode,
                new SimRig(placed, said -> {}),
                SECONDS,
                folder.getRoot().toPath(),
                station,
                SimRunner.Pace.FASTEST);
        return recording;
    }

    private static JsonElement recordingIn(String page) {
        Matcher found = RECORDING.matcher(page);
        assertTrue("the page carries no recording", found.find());
        return new Gson().fromJson(found.group(1), JsonElement.class);
    }

    private String whatTheBenchAnswersTheRun() throws IOException {
        bench = new SimBench(
                SimCatalog.of(ArmHalfUpTeleOp.class, ArmLetGoTeleOp.class),
                null,
                folder.newFolder().toPath(),
                SimBench.Waits.ofTheBench());
        SimRecording raised = ranOnARig("Arm half up", new ArmHalfUpTeleOp(), armTestStartingAt(-30));
        SimRecording fell = ranOnARig("Arm let go", new ArmLetGoTeleOp(), armTestStartingAt(45));
        SimRecording lowered = ranOnARig(
                "Lift down to its switch",
                new SimRigTest.LowersTheLiftUntilItsSwitch(),
                aLiftWithASwitchAtItsLowerStop());
        SimRecording toPosition = ranOnARig("Arm to 300", new ArmToThreeHundredTeleOp(), armTestStartingAt(-30));
        SimRecording spun =
                ranOnARig("Roller, wrist and spinner", new SimRigTest.SpinsSlewsAndTurns(), aRollerAWristAndASpinner());
        SimRecording fitted = ranOnARig(
                "Roller on a fit",
                new SimRigTest.SpinsSlewsAndTurns(),
                new SimDriverStation.Placement.OnARig(
                        Valid.value(RigName.of(SimRigTabTest.NAMED)),
                        SimRigTest.aStiffRollerOnReginaldsFrontFlywheelsFit()));
        SimRecording drawn = ranOnARig(
                "Roller on seed 7",
                new SimRigTest.SpinsSlewsAndTurns(),
                new SimDriverStation.Placement.OnARig(
                        Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.aRollerAWristAndASpinner(), 7L));
        SimRecording driven = ranOnARig(
                "Mecanum driven, strafed and turned",
                new SimRigTest.DrivesStrafesAndTurns(),
                new SimDriverStation.Placement.OnARig(
                        Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.aMecanumWithAnImuAndDeadWheels()));
        SimRecording driveFitted = ranOnARig(
                "Mecanum on a fit driven, strafed and turned",
                new SimRigTest.DrivesStrafesAndTurns(),
                new SimDriverStation.Placement.OnARig(
                        Valid.value(RigName.of(SimRigTabTest.NAMED)),
                        SimRigTest.aStiffMecanumOnReginaldsFrontFlywheelsFit()));
        SimDriverStation heldLeft = new SimDriverStation();
        heldLeft.set(1, SimDriverStation.State.fromJson(new Gson().fromJson(STRAFING_LEFT, JsonObject.class)));
        SimRecording steered = ranOnARig(
                "Reginald's TeleOp strafing left",
                SimCatalog.discover().find("RedTeleOp").get().opMode(),
                new SimDriverStation.Placement.OnARig(
                        Valid.value(RigName.of(SimRigTabTest.NAMED)), SimRigTest.aMecanumWithAnImuAndDeadWheels()),
                heldLeft);
        SimRecording starting = new SimRecording("Arm half up", SimCatalog.TELEOP);
        starting.madeOn(raised.madeOn());
        starting.onARig(armTestStartingAt(-30));
        JsonObject answers = new JsonObject();
        answers.add(
                "catalog",
                new Gson()
                        .fromJson(
                                bench.routes("ada").handle(TinyHttpServer.Request.of("GET", "/catalog", "")).body,
                                JsonElement.class));
        String seedOfTheRun = "/seed?opmode=" + java.net.URLEncoder.encode("Arm half up", StandardCharsets.UTF_8)
                + "&rig=" + SimRigTabTest.NAMED;
        answers.add(
                "seed",
                new Gson()
                        .fromJson(
                                bench.routes("ada").handle(TinyHttpServer.Request.of("GET", seedOfTheRun, "")).body,
                                JsonElement.class));
        answers.add(
                "seeded",
                new Gson()
                        .fromJson(
                                bench.routes("ada").handle(TinyHttpServer.Request.of("PUT", seedOfTheRun, SEEDED)).body,
                                JsonElement.class));
        answers.add("live", recordingIn(SimReplayPage.live(starting, "../../assets/", true)));
        answers.add("raised", recordingIn(SimReplayPage.written(raised)));
        answers.add("fell", recordingIn(SimReplayPage.written(fell)));
        answers.add("lowered", recordingIn(SimReplayPage.written(lowered)));
        answers.add("toPosition", recordingIn(SimReplayPage.written(toPosition)));
        answers.add("spun", recordingIn(SimReplayPage.written(spun)));
        answers.add("fitted", recordingIn(SimReplayPage.written(fitted)));
        answers.add("drawn", recordingIn(SimReplayPage.written(drawn)));
        answers.add("driven", recordingIn(SimReplayPage.written(driven)));
        answers.add("driveFitted", recordingIn(SimReplayPage.written(driveFitted)));
        answers.add("steered", recordingIn(SimReplayPage.written(steered)));
        return new GsonBuilder().serializeNulls().create().toJson(answers);
    }

    @Test
    public void everyPlaceholderTheRigsTemplateHoldsIsOneItsBrowserCheckFillsIn() throws IOException {
        String template;
        try (java.io.InputStream in = SimReplayPage.class.getResourceAsStream("rig-run.html")) {
            template = new String(in.readAllBytes(), StandardCharsets.UTF_8);
        }
        java.util.Set<String> holes = new java.util.TreeSet<>();
        Matcher found = Pattern.compile("__[A-Z_]+__").matcher(template);
        while (found.find()) {
            holes.add(found.group());
        }
        String check = new String(Files.readAllBytes(THE_CHECK), StandardCharsets.UTF_8);

        assertEquals(java.util.Set.of("__TITLE__", "__DATA__", "__GAMEPAD__"), holes);
        for (String hole : holes) {
            assertTrue(
                    "the browser check fills " + hole + " too, or it opens a page the bench would not serve",
                    check.contains("'" + hole + "'"));
        }
    }

    @Test
    public void halfPowerRaisesTheArmToItsUpperStopAtStallAndNoPowerLetsItFallToItsLowerStopInTheRunsPages()
            throws IOException {
        JsonObject answers = new Gson().fromJson(whatTheBenchAnswersTheRun(), JsonObject.class);

        JsonObject raised = lastArm(answers.getAsJsonObject("raised"));
        JsonObject fell = lastArm(answers.getAsJsonObject("fell"));
        assertEquals("upper", raised.get("stop").getAsString());
        assertEquals(90, raised.get("deg").getAsDouble(), 0);
        assertEquals(4.25, raised.get("amps").getAsDouble(), 0);
        assertEquals("lower", fell.get("stop").getAsString());
        assertEquals(-30, fell.get("deg").getAsDouble(), 0);
    }

    @Test
    public void theLiftLoweredUntilItsSwitchEndsAtItsLowerStopWithTheSwitchPressedInTheRunsPage() throws IOException {
        JsonObject lowered = lastRig(new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("lowered"));

        JsonObject lift = lowered.getAsJsonArray("lifts").get(0).getAsJsonObject();
        JsonObject liftDown = lowered.getAsJsonArray("switches").get(0).getAsJsonObject();
        assertEquals("lower", lift.get("stop").getAsString());
        assertEquals(0, lift.get("m").getAsDouble(), 0);
        assertEquals("liftDown", liftDown.get("name").getAsString());
        assertTrue(liftDown.get("pressed").getAsBoolean());
    }

    @Test
    public void anArmRunToThreeHundredTicksIsBusyUntilItSettlesThereInItsRunsPage() throws IOException {
        JsonObject answers = new Gson().fromJson(whatTheBenchAnswersTheRun(), JsonObject.class);

        JsonObject toPosition = answers.getAsJsonObject("toPosition");
        JsonObject first = armAt(toPosition, 1);
        JsonObject last = lastArm(toPosition);
        assertTrue(first.get("busy").getAsBoolean());
        assertEquals(false, last.get("busy").getAsBoolean());
        assertEquals(-30 + 300 * 360.0 / (28 * 60), last.get("deg").getAsDouble(), 5 * 360.0 / (28 * 60));
        assertEquals("none", last.get("stop").getAsString());
    }

    private static JsonObject armAt(JsonObject recording, int tick) {
        return recording
                .getAsJsonArray("ticks")
                .get(tick)
                .getAsJsonObject()
                .getAsJsonObject("rig")
                .getAsJsonArray("arms")
                .get(0)
                .getAsJsonObject();
    }

    @Test
    public void theRollerWristAndSpinnerEndAtFullSpeedLevelAndNineTenthsOfFullSpeedInTheRunsPage() throws IOException {
        JsonObject spun = lastRig(new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("spun"));

        JsonObject roller = spun.getAsJsonArray("rollers").get(0).getAsJsonObject();
        JsonObject wrist = spun.getAsJsonArray("servos").get(0).getAsJsonObject();
        JsonObject spinner = spun.getAsJsonArray("crservos").get(0).getAsJsonObject();
        assertEquals(1200, roller.get("rpm").getAsDouble(), 0.5);
        assertEquals(0, wrist.get("deg").getAsDouble(), 0);
        assertEquals(2400, spinner.get("us").getAsDouble(), 0);
        assertEquals(90, spinner.get("rpm").getAsDouble(), 0);
    }

    @Test
    public void aRollerAtFullPowerOnSeedSevenDipsTheBatteryWhichRecoversAsItComesUpToSpeedOnAVaryingLoopInTheRunsPage()
            throws IOException {
        JsonObject drawn = new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("drawn");

        List<Double> volts = new java.util.ArrayList<>();
        java.util.Set<Double> loops = new java.util.HashSet<>();
        for (JsonElement tick : drawn.getAsJsonArray("ticks")) {
            JsonObject rig = tick.getAsJsonObject().getAsJsonObject("rig");
            volts.add(rig.get("volts").getAsDouble());
            loops.add(rig.get("loopS").getAsDouble());
        }
        double least = java.util.Collections.min(volts);
        assertEquals(7, drawn.getAsJsonObject("rig").get("seed").getAsLong());
        assertTrue(volts.toString(), volts.get(0) >= 12 && volts.get(0) <= 13.8);
        assertTrue(volts.toString(), least < volts.get(0) - 0.3);
        assertTrue(volts.toString(), volts.get(volts.size() - 1) > least + 0.3);
        assertTrue(volts.indexOf(least) + " of " + volts.size(), volts.indexOf(least) < 10);
        assertTrue(loops.toString(), loops.size() > 8);
        assertTrue(loops.toString(), loops.stream().anyMatch(loop -> loop >= 0.08));
    }

    @Test
    public void aMecanumDrivenForwardThenStrafedLeftThenTurnedLeftEndsAheadToTheLeftAndTurnedInItsRunsPage()
            throws IOException {
        JsonObject driven = new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("driven");

        JsonObject forward = drivetrainAt(driven, 50);
        JsonObject strafed = drivetrainAt(driven, 100);
        JsonObject turned = drivetrainAt(driven, driven.getAsJsonArray("ticks").size() - 1);
        assertTrue(forward.toString(), forward.get("x").getAsDouble() > 0.3);
        assertEquals(forward.toString(), 0, forward.get("y").getAsDouble(), 0.02);
        assertTrue(strafed.toString(), strafed.get("y").getAsDouble() > 0.2);
        assertTrue(turned.toString(), turned.get("headingDeg").getAsDouble() > 30);
        assertEquals(4, turned.getAsJsonArray("motors").size());
        StringBuilder idled = new StringBuilder();
        for (JsonElement tick : driven.getAsJsonArray("ticks")) {
            JsonElement each = tick.getAsJsonObject().getAsJsonObject("rig").get("idled");
            idled.append(each == null ? "" : each.toString());
        }
        assertTrue(idled.toString(), idled.toString().contains("lift"));
    }

    @Test
    public void reginaldsTeleOpHeldLeftOnTheLeftStickStrafesTheMecanumLeftAndItsPageCarriesTheStickEachTick()
            throws IOException {
        JsonObject steered = new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("steered");

        int last = steered.getAsJsonArray("ticks").size() - 1;
        JsonObject held = steered.getAsJsonArray("ticks")
                .get(last)
                .getAsJsonObject()
                .getAsJsonObject("gamepads")
                .getAsJsonObject("1");
        assertEquals(-1, held.get("left_stick_x").getAsDouble(), 0);
        assertTrue(
                drivetrainAt(steered, last).toString(),
                drivetrainAt(steered, last).get("y").getAsDouble() > 0.3);
        assertEquals(
                drivetrainAt(steered, last).toString(),
                0,
                drivetrainAt(steered, last).get("x").getAsDouble(),
                0.02);
    }

    private static JsonObject drivetrainAt(JsonObject recording, int tick) {
        return recording
                .getAsJsonArray("ticks")
                .get(tick)
                .getAsJsonObject()
                .getAsJsonObject("rig")
                .getAsJsonArray("drivetrains")
                .get(0)
                .getAsJsonObject();
    }

    @Test
    public void anExactRunsPageCarriesNoSeed() throws IOException {
        JsonObject raised = new Gson()
                .fromJson(whatTheBenchAnswersTheRun(), JsonObject.class)
                .getAsJsonObject("raised");

        assertTrue(
                raised.getAsJsonObject("rig").toString(),
                !raised.getAsJsonObject("rig").has("seed"));
    }

    private static JsonObject lastArm(JsonObject recording) {
        return lastRig(recording).getAsJsonArray("arms").get(0).getAsJsonObject();
    }

    private static JsonObject lastRig(JsonObject recording) {
        com.google.gson.JsonArray ticks = recording.getAsJsonArray("ticks");
        return ticks.get(ticks.size() - 1).getAsJsonObject().getAsJsonObject("rig");
    }

    @Test
    public void whatTheRunPagesBrowserCheckIsAnsweredIsShapedAsTheBenchAnswersIt() throws IOException {
        String answered = whatTheBenchAnswersTheRun();

        if (Boolean.getBoolean(SimTrace.REGENERATE)) {
            RepoFile.write(WHAT_THE_RUN_IS_ANSWERED, answered.getBytes(StandardCharsets.UTF_8));
            throw new AssertionError("regenerated " + WHAT_THE_RUN_IS_ANSWERED.toAbsolutePath()
                    + ". A run that wrote the answers has not checked them: read the diff, then re-run without -D"
                    + SimTrace.REGENERATE + ".");
        }
        assertTrue(
                "no answers at " + WHAT_THE_RUN_IS_ANSWERED.toAbsolutePath() + " for the rig run's check. Write"
                        + " them with:\n  ./gradlew :TeamCode:testDebugUnitTest --rerun -D" + SimTrace.REGENERATE
                        + "=true --tests '*SimRigRunPageTest*'",
                Files.isRegularFile(WHAT_THE_RUN_IS_ANSWERED));
        JsonElement kept = new Gson()
                .fromJson(
                        new String(Files.readAllBytes(WHAT_THE_RUN_IS_ANSWERED), StandardCharsets.UTF_8),
                        JsonElement.class);
        assertEquals(
                "the answers " + THE_CHECK + " gives the rig run's pages are no longer as the bench gives them;"
                        + " regenerate with -D" + SimTrace.REGENERATE + "=true --tests '*SimRigRunPageTest*'",
                new Gson().fromJson(answered, JsonElement.class),
                kept);
    }

    @Test
    public void theBrowserCheckRunsTheOpModeItsAnswersWereMadeWithOnTheRigTheyWereMadeOn() throws IOException {
        String check = new String(Files.readAllBytes(THE_CHECK), StandardCharsets.UTF_8);

        for (String sent : List.of("Arm half up", SimRigTabTest.NAMED, SEEDED)) {
            assertTrue(THE_CHECK + " expects the tab to send " + sent, check.contains("'" + sent + "'"));
        }
    }
}
