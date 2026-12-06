package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.google.gson.Gson;
import com.google.gson.JsonObject;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.sim.SimRunStream.Outcome;
import org.firstinspires.ftc.teamcode.simcore.Configuration;
import org.firstinspires.ftc.teamcode.simcore.Constant;
import org.firstinspires.ftc.teamcode.simcore.Constants;
import org.firstinspires.ftc.teamcode.simcore.DeviceName;
import org.firstinspires.ftc.teamcode.simcore.Directions;
import org.firstinspires.ftc.teamcode.simcore.DriveLayout;
import org.firstinspires.ftc.teamcode.simcore.DriveSlot;
import org.firstinspires.ftc.teamcode.simcore.EncoderReads;
import org.firstinspires.ftc.teamcode.simcore.Facing;
import org.firstinspires.ftc.teamcode.simcore.Field;
import org.firstinspires.ftc.teamcode.simcore.Flywheels;
import org.firstinspires.ftc.teamcode.simcore.Handover;
import org.firstinspires.ftc.teamcode.simcore.HardStop;
import org.firstinspires.ftc.teamcode.simcore.HubMounting;
import org.firstinspires.ftc.teamcode.simcore.Intake;
import org.firstinspires.ftc.teamcode.simcore.Launch;
import org.firstinspires.ftc.teamcode.simcore.Mechanism;
import org.firstinspires.ftc.teamcode.simcore.MechanismName;
import org.firstinspires.ftc.teamcode.simcore.Overrides;
import org.firstinspires.ftc.teamcode.simcore.RigName;
import org.firstinspires.ftc.teamcode.simcore.RigWorld;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.firstinspires.ftc.teamcode.simcore.Spinner;
import org.junit.Test;

public class SimRunStreamTest {
    private static final class Heard implements SimRunStream.Listener {
        final List<String> events = new ArrayList<>();
        final List<SimRunStream.TickLine> lines = new ArrayList<>();
        final List<JsonObject> ticks = new ArrayList<>();
        String outcome;

        @Override
        public void started() {
            events.add("started");
        }

        @Override
        public void tick(SimRunStream.TickLine tick) {
            events.add("tick");
            lines.add(tick);
            ticks.add(tick.json());
        }

        @Override
        public void finished(String outcome) {
            events.add("finished");
            this.outcome = outcome;
        }
    }

    private static SimRecording.Tick tick(double seconds, String step) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("xError", 0.25);
        return SimRecording.Tick.at(
                        seconds,
                        new Pose2d(12.5, -3, Math.PI / 2),
                        step,
                        new double[] {1, 0.75, -0.5, 0.25},
                        List.of(packet))
                .tick();
    }

    @Test
    public void startedEachTickAndTheOutcomeAreOneLineEachAndReadBackAsWhatTheySaid() {
        Heard heard = new Heard();

        SimRunStream.accept(SimRunStream.started(), heard);
        SimRunStream.accept(SimRunStream.tick(tick(0.5, "2. driveTo 24, 0, 0")), heard);
        SimRunStream.accept(SimRunStream.tick(tick(1.0 / 3, "3. rounding")), heard);
        SimRunStream.accept(SimRunStream.finished(Outcome.done()), heard);

        assertEquals(List.of("started", "tick", "tick", "finished"), heard.events);
        JsonObject first = heard.ticks.get(0);
        assertEquals(0.5, heard.lines.get(0).seconds(), 0);
        assertEquals(12.5, first.get("x").getAsDouble(), 0);
        assertEquals(-3, first.get("y").getAsDouble(), 0);
        assertEquals(Math.PI / 2, first.get("heading").getAsDouble(), 0.001);
        assertEquals("2. driveTo 24, 0, 0", first.get("step").getAsString());
        assertEquals(4, first.getAsJsonArray("powers").size());
        assertEquals(
                0.25,
                first.getAsJsonArray("packets")
                        .get(0)
                        .getAsJsonObject()
                        .getAsJsonObject("data")
                        .get("xError")
                        .getAsDouble(),
                0);
        assertEquals(
                "rounded to three decimals on the wire",
                0.333,
                heard.lines.get(1).seconds(),
                0);
        assertEquals("done", heard.outcome);
    }

    @Test
    public void aTickCarriesTheBallsAndTheScore() {
        Heard heard = new Heard();
        SimRecording.Tick balls = SimRecording.Tick.at(1, new Pose2d(0, 0, 0), "", new double[] {0, 0, 0, 0}, List.of())
                .withBalls(new double[][] {{1, 2, 1.39}, null, {3, 4, 30.5}})
                .scoring(java.util.Map.of("Red", 2))
                .tick();

        SimRunStream.accept(SimRunStream.tick(balls), heard);
        SimRunStream.accept(SimRunStream.tick(tick(2, "quiet")), heard);

        JsonObject first = heard.ticks.get(0);
        assertEquals("[[1.0,2.0,1.39],null,[3.0,4.0,30.5]]", first.get("pieces").toString());
        assertEquals(2, first.getAsJsonObject("scored").get("Red").getAsInt());
        JsonObject quiet = heard.ticks.get(1);
        assertFalse("nothing scored: nothing said", quiet.has("scored"));
    }

    @Test
    public void aTickSaysWhatTheRobotHoldsAndHowItsIntakeSpinnerAndRampTurnAndHowFarTheSpinnerHasTurned() {
        Heard heard = new Heard();
        SimRecording.Tick taking = SimRecording.Tick.at(
                        1, new Pose2d(0, 0, 0), "", new double[] {0, 0, 0, 0}, List.of())
                .turning(new SimRecording.Mechanisms(
                        1,
                        Intake.Way.IN,
                        new Spinner.Turning(Spinner.Way.CLOCKWISE, 0.9),
                        3.25,
                        36.45,
                        true,
                        1,
                        Handover.Why.HANDING,
                        new Flywheels.Turning(Flywheels.Way.LAUNCHING, 2571.5, 508.5),
                        new Flywheels.Turning(Flywheels.Way.WRONG_WAY, -100, -20),
                        1,
                        new SimRecording.Chamber.Holds(Launch.Why.BACK_WHEEL_WRONG_WAY)))
                .tick();

        SimRunStream.accept(SimRunStream.tick(taking), heard);
        SimRunStream.accept(SimRunStream.tick(tick(2, "quiet")), heard);

        assertEquals(
                "{\"held\":1,\"intake\":\"in\",\"spinner\":{\"way\":\"clockwise\",\"speed\":0.9,\"turns\":3.25},"
                        + "\"ramp\":{\"degrees\":36.45,\"up\":true},\"fed\":1,\"handing\":\"handing\","
                        + "\"flywheels\":{\"front\":{\"way\":\"launching\",\"rpm\":2571.5},"
                        + "\"back\":{\"way\":\"wrong_way\",\"rpm\":-100.0},\"mismatch\":528.5},"
                        + "\"launcher\":{\"launched\":1,\"stays\":\"back_wheel_wrong_way\"}}",
                heard.ticks.get(0).get("mechanisms").toString());
        assertEquals(
                "a still robot holding nothing says so",
                "{\"held\":0,\"intake\":\"still\",\"spinner\":{\"way\":\"still\",\"speed\":0.0,\"turns\":0.0},"
                        + "\"ramp\":{\"degrees\":0.0,\"up\":false},\"fed\":0,"
                        + "\"handing\":\"spinner_not_clockwise\","
                        + "\"flywheels\":{\"front\":{\"way\":\"still\",\"rpm\":0.0},"
                        + "\"back\":{\"way\":\"still\",\"rpm\":0.0},\"mismatch\":0.0},"
                        + "\"launcher\":{\"launched\":0}}",
                heard.ticks.get(1).get("mechanisms").toString());
    }

    @Test
    public void aTickSaysAHivesTiltOnlyWhileItIsNotLeaningTheWayTheFieldWasSetUp() {
        Heard heard = new Heard();
        Field.Hive blue = SimRobot.FIELD.hive("Blue Hive <1>").orElseThrow();
        Field.Hive red = SimRobot.FIELD.hive("Red Hive <1>").orElseThrow();
        SimRecording.Tick asSetUp = tilted(
                1,
                java.util.Map.of(
                        blue.alliance(),
                        blue.tilt().degrees(),
                        red.alliance(),
                        red.tilt().degrees()));
        SimRecording.Tick tipped = tilted(
                2,
                java.util.Map.of(
                        blue.alliance(),
                        -blue.tilt().degrees(),
                        red.alliance(),
                        red.tilt().degrees()));
        SimRecording.Tick tippedBack = tilted(
                3,
                java.util.Map.of(
                        blue.alliance(),
                        blue.tilt().degrees(),
                        red.alliance(),
                        red.tilt().degrees()));

        SimRunStream.accept(SimRunStream.tick(asSetUp), heard);
        SimRunStream.accept(SimRunStream.tick(tipped), heard);
        SimRunStream.accept(SimRunStream.tick(tippedBack), heard);

        assertFalse(
                "every hive leans as the field was set up: nothing said",
                heard.ticks.get(0).has("tilt"));
        JsonObject tilt = heard.ticks.get(1).getAsJsonObject("tilt");
        assertEquals(-blue.tilt().degrees(), tilt.get("Blue").getAsDouble(), 0);
        assertFalse("the hive that has not tipped says nothing", tilt.has("Red"));
        assertFalse(
                "the hive that has tipped back says nothing again",
                heard.ticks.get(2).has("tilt"));
    }

    private static SimRecording.Tick tilted(double seconds, java.util.Map<String, Double> tilt) {
        return SimRecording.Tick.at(seconds, new Pose2d(0, 0, 0), "", new double[] {0, 0, 0, 0}, List.of())
                .tilted(tilt)
                .tick();
    }

    @Test
    public void everyLineIsOneLine() {
        assertTrue(SimRunStream.started().indexOf('\n') < 0);
        assertTrue(SimRunStream.tick(tick(0, "a\nstep")).indexOf('\n') < 0);
        assertTrue(SimRunStream.finished("timed out\nlate").indexOf('\n') < 0);
    }

    @Test
    public void aLineThatIsNoneOfTheseIsRefusedNotMistakenForATick() {
        Heard heard = new Heard();
        for (String line : List.of("{\"foo\": 1}", "not json", "", "[]")) {
            try {
                SimRunStream.accept(line, heard);
                fail("accepted " + line);
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains(line));
            }
        }
        assertTrue(heard.events.isEmpty());
        assertNull(heard.outcome);
    }

    @Test
    public void aTickAChildWroteIsKeptAsTheLineItPrinted() {
        Heard heard = new Heard();
        String line = SimRunStream.tick(tick(0.5, "1. <aim> & 'launch' = go"));

        SimRunStream.accept(line, heard);

        assertEquals(line, heard.lines.get(0).text());
        assertEquals(0.5, heard.lines.get(0).seconds(), 0);
    }

    @Test
    public void aTickWrittenAnyOtherWayIsKeptAsAChildWouldHaveWrittenIt() {
        Heard heard = new Heard();

        SimRunStream.accept("{\"t\": 0.5, \"x\": 1.50, \"flag\": TRUE, \"step\": \"it\\'s\"}", heard);

        assertEquals(
                "{\"t\":0.5,\"x\":1.50,\"flag\":true,\"step\":\"it\\u0027s\"}",
                heard.lines.get(0).text());
    }

    @Test
    public void aKeptTickIsItsTextAndItsTimeAndNoTreeOfIt() {
        java.util.Map<String, Class<?>> fields = new java.util.TreeMap<>();
        for (java.lang.reflect.Field field : SimRunStream.TickLine.class.getDeclaredFields()) {
            if (!java.lang.reflect.Modifier.isStatic(field.getModifiers())) {
                fields.put(field.getName(), field.getType());
            }
        }

        assertEquals(java.util.Map.of("seconds", double.class, "text", String.class), fields);
    }

    @Test
    public void aTickIsStrictJsonOrItIsRefusedSinceItIsServedAsItCame() {
        Heard heard = new Heard();
        for (String line : List.of(
                "{t: 0.5, x: 1}",
                "{'t': 0.5, 'x': 1}",
                "{\"t\": NaN, \"x\": 1}",
                "{\"t\": 0.5, \"x\": Infinity}",
                "{\"t\": 0.5, \"x\": 1,}",
                "{\"t\": 0.5, \"x\": 1} // and a comment",
                "{\"t\": \"soon\", \"x\": 1}")) {
            try {
                SimRunStream.accept(line, heard);
                fail("accepted " + line);
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains(line));
            }
        }
        assertTrue(heard.events.isEmpty());
    }

    @Test
    public void theChildSaysItsProtocolFirstAndABenchOfTheSameVersionConsumesIt() {
        String hello = SimRunStream.hello();
        assertEquals(1, hello.split("\n").length);
        assertNull("a hello is consumed; the next line is content", SimRunStream.afterHello(hello));
        assertEquals(SimRunStream.PROTOCOL, SimRunStream.protocolOf(hello));
    }

    @Test
    public void aVersionOneChildPrintsNoHelloSoItsFirstLineIsContentAndStillReads() {
        assertEquals(1, SimRunStream.OLDEST_PROTOCOL_READ);
        assertEquals("a catalog line comes back as it was", "[]", SimRunStream.afterHello("[]"));
        assertEquals(1, SimRunStream.protocolOf("[]"));
        Heard heard = new Heard();
        String[] versionOne = {
            "{\"started\":true}",
            "{\"t\":0.5,\"x\":1.0,\"y\":2.0,\"heading\":0.0,\"step\":\"1. go\",\"powers\":[0.5,0.5,0.5,0.5],\"packets\":[]}",
            "{\"outcome\":\"done\"}",
        };
        String first = SimRunStream.afterHello(versionOne[0]);
        assertEquals(versionOne[0], first);
        SimRunStream.accept(first, heard);
        SimRunStream.accept(versionOne[1], heard);
        SimRunStream.accept(versionOne[2], heard);
        assertEquals(List.of("started", "tick", "finished"), heard.events);
        assertEquals("1. go", heard.ticks.get(0).get("step").getAsString());
        assertEquals(0.5, heard.lines.get(0).seconds(), 0);
        assertEquals("done", heard.outcome);
    }

    @Test
    public void aChildOfANewerProtocolIsRefusedByName() {
        int newer = SimRunStream.PROTOCOL + 1;
        try {
            SimRunStream.afterHello("{\"protocol\":" + newer + "}");
            fail("a newer child prints lines this bench cannot read");
        } catch (SimRunStream.WrongProtocol e) {
            assertEquals(newer, e.childProtocol);
            assertTrue(e.getMessage(), e.getMessage().contains("protocol " + newer));
            assertTrue(e.getMessage(), e.getMessage().contains("protocol " + SimRunStream.PROTOCOL));
            assertTrue(
                    "the fix is the server's, not the sources'", e.getMessage().contains("server"));
        }
    }

    @Test
    public void aChildOlderThanTheOldestReadIsRefusedByName() {
        int older = SimRunStream.OLDEST_PROTOCOL_READ - 1;
        try {
            SimRunStream.afterHello("{\"protocol\":" + older + "}");
            fail("an older child prints lines this bench no longer reads");
        } catch (SimRunStream.WrongProtocol e) {
            assertEquals(older, e.childProtocol);
            assertTrue(e.getMessage(), e.getMessage().contains("protocol " + older));
            assertTrue("the fix is the sources'", e.getMessage().toLowerCase().contains("pull"));
        }
    }

    @Test
    public void theOutcomesAreNamedHereAsTheGlossarySaysThem() {
        assertEquals("done", Outcome.done());
        assertTrue(Outcome.wrongProtocol(3).startsWith("wrong protocol"));
        assertEquals("stopped", Outcome.stopped());
        assertEquals("timed out after 0.3s", Outcome.timedOut(0.3));
        assertEquals("build failed", Outcome.buildFailed());
        assertEquals("child exited with code 3", Outcome.childExited(3));
        assertTrue(Outcome.failed(new IllegalStateException("boom")).startsWith("failed: "));
        assertTrue(Outcome.killed(1.3, "the op mode did not return").startsWith("killed after 1.3s"));
        assertTrue(Outcome.killedAfterStop(2.0).startsWith("killed 2.0s after Stop"));
        assertTrue(Outcome.noOpModeNamed("org.example.Nope").contains("org.example.Nope"));
    }

    @Test
    public void aChildOfThisVersionIsToldWhereToStartAndWhichRobot() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), new Pose2d(12, -7, 1.5), 3L, RobotDescription.reginalds());

        assertEquals(SimRunStream.PROTOCOL, handshake.protocol);
        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                SimDriverStation.startLine(new Pose2d(12, -7, 1.5), 3L, RobotDescription.reginalds()),
                handshake.startLine);
    }

    private static final SimDriverStation.Placement.OnARig ON_ARM_TEST =
            new SimDriverStation.Placement.OnARig(Valid.value(RigName.of("arm-test")), SimRigTest.rigStartingAt(-30));

    @Test
    public void aChildOfThisVersionIsToldWhichRigToRunOnAsSaved() {
        SimRunStream.Handshake handshake = SimRunStream.handshake(SimRunStream.hello(), ON_ARM_TEST);

        assertFalse(handshake.message, handshake.refused());
        assertEquals(SimDriverStation.startLine(ON_ARM_TEST), handshake.startLine);
    }

    @Test
    public void aChildThatRunsOnARigSpeaksProtocolFifteen() {
        assertEquals(15, SimRunStream.RIG_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.RIG_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeRigsIsRefusedARigRunByNameAndToldTheFixButStillRunsOnTheField() {
        int older = SimRunStream.RIG_PROTOCOL - 1;

        SimRunStream.Handshake onARig = SimRunStream.handshake(SimRunStream.helloOf(older), ON_ARM_TEST);
        SimRunStream.Handshake onTheField = SimRunStream.handshake(
                SimRunStream.helloOf(older), StartPoses.ORIGIN, null, RobotDescription.reginalds());

        assertEquals(SimRunStream.Outcome.cannotRunOnARig(older), onARig.outcome);
        assertTrue(onARig.outcome, onARig.outcome.startsWith("wrong protocol"));
        assertTrue(onARig.message, onARig.message.contains("protocol " + older));
        assertTrue(onARig.message, onARig.message.contains("protocol " + SimRunStream.RIG_PROTOCOL));
        assertTrue(onARig.message, onARig.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", onARig.startLine);
        assertFalse(onTheField.message, onTheField.refused());
    }

    @Test
    public void aChildThatRunsALiftOrALimitSwitchSpeaksProtocolSixteen() {
        assertEquals(16, SimRunStream.LIFT_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.LIFT_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeLiftsIsRefusedARigWithALiftOrASwitchButStillRunsARigOfArms() {
        int older = SimRunStream.LIFT_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig lifting = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("lift-test")), SimRigTest.aLiftWithASwitchAtItsLowerStop());

        SimRunStream.Handshake withALift = SimRunStream.handshake(SimRunStream.helloOf(older), lifting);
        SimRunStream.Handshake ofArms = SimRunStream.handshake(SimRunStream.helloOf(older), ON_ARM_TEST);

        assertEquals(SimRunStream.Outcome.cannotRunALiftOrSwitch(older), withALift.outcome);
        assertTrue(withALift.outcome, withALift.outcome.startsWith("wrong protocol"));
        assertTrue(withALift.message, withALift.message.contains("protocol " + SimRunStream.LIFT_PROTOCOL));
        assertTrue(withALift.message, withALift.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", withALift.startLine);
        assertFalse(ofArms.message, ofArms.refused());
    }

    @Test
    public void aChildThatRunsARollerOrAServoSpeaksProtocolSeventeen() {
        assertEquals(17, SimRunStream.SERVO_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.SERVO_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeServosIsRefusedARigWithARollerOrAServoButStillRunsARigWithALift() {
        int older = SimRunStream.SERVO_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig turning = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("servo-test")), SimRigTest.aRollerAWristAndASpinner());
        SimDriverStation.Placement.OnARig lifting = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("lift-test")), SimRigTest.aLiftWithASwitchAtItsLowerStop());

        SimRunStream.Handshake withAServo = SimRunStream.handshake(SimRunStream.helloOf(older), turning);
        SimRunStream.Handshake withALift = SimRunStream.handshake(SimRunStream.helloOf(older), lifting);

        assertEquals(SimRunStream.Outcome.cannotRunARollerOrServo(older), withAServo.outcome);
        assertTrue(withAServo.outcome, withAServo.outcome.startsWith("wrong protocol"));
        assertTrue(withAServo.message, withAServo.message.contains("protocol " + SimRunStream.SERVO_PROTOCOL));
        assertTrue(withAServo.message, withAServo.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", withAServo.startLine);
        assertFalse(withALift.message, withALift.refused());
    }

    @Test
    public void aChildThatRunsADrivetrainSpeaksProtocolTwenty() {
        assertEquals(20, SimRunStream.DRIVETRAIN_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.DRIVETRAIN_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeDrivetrainsIsRefusedARigWithOneButStillRunsARigWithAServo() {
        int older = SimRunStream.DRIVETRAIN_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig driving = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("drive-test")), SimRigTest.aMecanumWithAnImuAndDeadWheels());
        SimDriverStation.Placement.OnARig turning = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("servo-test")), SimRigTest.aRollerAWristAndASpinner());

        SimRunStream.Handshake withADrivetrain = SimRunStream.handshake(SimRunStream.helloOf(older), driving);
        SimRunStream.Handshake withAServo = SimRunStream.handshake(SimRunStream.helloOf(older), turning);
        SimRunStream.Handshake beforeLifts =
                SimRunStream.handshake(SimRunStream.helloOf(SimRunStream.LIFT_PROTOCOL - 1), driving);

        assertEquals(SimRunStream.Outcome.cannotRunADrivetrain(older), withADrivetrain.outcome);
        assertTrue(withADrivetrain.outcome, withADrivetrain.outcome.startsWith("wrong protocol"));
        assertTrue(
                withADrivetrain.message,
                withADrivetrain.message.contains("protocol " + SimRunStream.DRIVETRAIN_PROTOCOL));
        assertTrue(withADrivetrain.message, withADrivetrain.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", withADrivetrain.startLine);
        assertFalse(withAServo.message, withAServo.refused());
        assertEquals(SimRunStream.Outcome.cannotRunADrivetrain(SimRunStream.LIFT_PROTOCOL - 1), beforeLifts.outcome);
    }

    @Test
    public void aChildThatRunsADrivetrainOnFittedValuesSpeaksProtocolTwentyOne() {
        assertEquals(21, SimRunStream.FITTED_DRIVETRAIN_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.FITTED_DRIVETRAIN_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeFittedDrivetrainsIsRefusedARigWithOneButStillRunsADrivetrainOnPhysicalValues() {
        int older = SimRunStream.FITTED_DRIVETRAIN_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig fitted = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("drive-test")), SimRigTest.aStiffMecanumOnReginaldsFrontFlywheelsFit());
        SimDriverStation.Placement.OnARig physical = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("drive-test")), SimRigTest.aMecanumWithAnImuAndDeadWheels());

        SimRunStream.Handshake onFitted = SimRunStream.handshake(SimRunStream.helloOf(older), fitted);
        SimRunStream.Handshake onPhysical = SimRunStream.handshake(SimRunStream.helloOf(older), physical);
        SimRunStream.Handshake fromBeforeDrivetrains =
                SimRunStream.handshake(SimRunStream.helloOf(SimRunStream.DRIVETRAIN_PROTOCOL - 1), fitted);

        assertEquals(SimRunStream.Outcome.cannotRunAFittedDrivetrain(older), onFitted.outcome);
        assertEquals(
                "wrong protocol: the simulator speaks 20 and runs a rig's drivetrain on its physical values only; a"
                        + " drivetrain on fitted values needs 21",
                onFitted.outcome);
        assertTrue(onFitted.message, onFitted.message.contains("protocol 21"));
        assertTrue(onFitted.message, onFitted.message.contains("Pull develop, or put the rig's drivetrain back on"));
        assertNull("a refused run is sent nothing", onFitted.startLine);
        assertFalse(onPhysical.message, onPhysical.refused());
        assertEquals(
                SimRunStream.Outcome.cannotRunADrivetrain(SimRunStream.DRIVETRAIN_PROTOCOL - 1),
                fromBeforeDrivetrains.outcome);
    }

    @Test
    public void aTickOnARigCarriesTheDrivetrainsPoseVelocityAndEachMotor() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .onARig(
                        new RigWorld.Readings(List.of(new RigWorld.DrivetrainReading(
                                Valid.value(MechanismName.of("drivetrain")),
                                DriveLayout.TANK,
                                1.23456,
                                -0.5,
                                90.12345,
                                0.25,
                                0,
                                -12.5,
                                List.of(new RigWorld.DriveMotorReading(
                                        Valid.value(DeviceName.of("left")), DriveSlot.LEFT, 0.75, 2.5, false))))),
                        List.of())
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        assertEquals(
                "[{\"name\":\"drivetrain\",\"kind\":\"tank\",\"x\":1.235,\"y\":-0.5,\"headingDeg\":90.123,"
                        + "\"forward\":0.25,\"left\":0.0,\"degPerS\":-12.5,\"motors\":[{\"name\":\"left\","
                        + "\"slot\":\"left\",\"power\":0.75,\"amps\":2.5,\"busy\":false}]}]",
                heard.ticks.get(0).getAsJsonObject("rig").get("drivetrains").toString());
    }

    @Test
    public void aTickOnARigCarriesWhatTheDriverHoldsOnEachGamepadThatIsNotAtRest() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .drivenBy(
                        SimDriverStation.State.fromJson(
                                new Gson().fromJson("{\"left_stick_y\":-0.5,\"cross\":true}", JsonObject.class)),
                        SimDriverStation.State.fromJson(new JsonObject()))
                .onARig(
                        new RigWorld.Readings(
                                List.of(), List.of(), List.of(), List.of(), List.of(), List.of(), 12, 0.02),
                        List.of())
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        JsonObject gamepads = heard.ticks.get(0).getAsJsonObject("gamepads");
        assertEquals(-0.5, gamepads.getAsJsonObject("1").get("left_stick_y").getAsDouble(), 0);
        assertTrue(gamepads.getAsJsonObject("1").get("cross").getAsBoolean());
        assertFalse("a gamepad at rest is left out", gamepads.has("2"));
    }

    @Test
    public void aTickOnARigCarriesTheBatteryVoltageAndTheLoopPeriod() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .onARig(
                        new RigWorld.Readings(
                                List.of(), List.of(), List.of(), List.of(), List.of(), List.of(), 11.23456, 0.0234567),
                        List.of())
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        JsonObject rig = heard.ticks.get(0).getAsJsonObject("rig");
        assertEquals(11.235, rig.get("volts").getAsDouble(), 0);
        assertEquals(0.023, rig.get("loopS").getAsDouble(), 0);
    }

    @Test
    public void aChildThatRunsARigsConditionsAndSeedSpeaksProtocolEighteen() {
        assertEquals(18, SimRunStream.CONDITIONS_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.CONDITIONS_PROTOCOL);
    }

    @Test
    public void
            aChildFromBeforeConditionsIsRefusedARigOnASeedOrWithItsConditionsChangedButStillRunsTheExactRigAsBuilt() {
        int older = SimRunStream.CONDITIONS_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig seeded = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("arm-test")), SimRigTest.rigStartingAt(-30), 7L);
        SimDriverStation.Placement.OnARig stiff = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("arm-test")), SimRigTest.stiffStartingAt(-30));

        SimRunStream.Handshake onASeed = SimRunStream.handshake(SimRunStream.helloOf(older), seeded);
        SimRunStream.Handshake withConditions = SimRunStream.handshake(SimRunStream.helloOf(older), stiff);
        SimRunStream.Handshake exact = SimRunStream.handshake(SimRunStream.helloOf(older), ON_ARM_TEST);

        assertEquals(SimRunStream.Outcome.cannotRunConditionsOrASeed(older), onASeed.outcome);
        assertEquals(SimRunStream.Outcome.cannotRunConditionsOrASeed(older), withConditions.outcome);
        assertTrue(onASeed.outcome, onASeed.outcome.startsWith("wrong protocol"));
        assertTrue(onASeed.message, onASeed.message.contains("protocol " + SimRunStream.CONDITIONS_PROTOCOL));
        assertTrue(onASeed.message, onASeed.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", onASeed.startLine);
        assertFalse(exact.message, exact.refused());
    }

    @Test
    public void aChildThatRunsAMechanismOnFittedValuesSpeaksProtocolNineteen() {
        assertEquals(19, SimRunStream.FITTED_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.FITTED_PROTOCOL);
    }

    @Test
    public void aChildFromBeforeFittedValuesIsRefusedARigWithAFittedMechanismButStillRunsOneOnPhysicalValues() {
        int older = SimRunStream.FITTED_PROTOCOL - 1;
        SimDriverStation.Placement.OnARig fitted = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("roller-test")), SimRigTest.aStiffRollerOnReginaldsFrontFlywheelsFit());
        SimDriverStation.Placement.OnARig physical = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("roller-test")), SimRigTest.aStiffRollerAWristAndASpinner());

        SimRunStream.Handshake onFitted = SimRunStream.handshake(SimRunStream.helloOf(older), fitted);
        SimRunStream.Handshake onPhysical = SimRunStream.handshake(SimRunStream.helloOf(older), physical);
        SimRunStream.Handshake fromBeforeServos =
                SimRunStream.handshake(SimRunStream.helloOf(SimRunStream.SERVO_PROTOCOL - 1), fitted);

        assertEquals(SimRunStream.Outcome.cannotRunFittedValues(older), onFitted.outcome);
        assertTrue(onFitted.outcome, onFitted.outcome.startsWith("wrong protocol"));
        assertTrue(onFitted.message, onFitted.message.contains("protocol " + SimRunStream.FITTED_PROTOCOL));
        assertTrue(onFitted.message, onFitted.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", onFitted.startLine);
        assertFalse(onPhysical.message, onPhysical.refused());
        assertEquals(
                SimRunStream.Outcome.cannotRunFittedValues(SimRunStream.SERVO_PROTOCOL - 1), fromBeforeServos.outcome);
    }

    @Test
    public void aChildOfThisVersionIsToldTheSeedItsRigIsDrawnFrom() {
        SimDriverStation.Placement.OnARig seeded = new SimDriverStation.Placement.OnARig(
                Valid.value(RigName.of("arm-test")), SimRigTest.rigStartingAt(-30), 7L);

        SimRunStream.Handshake handshake = SimRunStream.handshake(SimRunStream.hello(), seeded);
        SimDriverStation heard = new SimDriverStation();
        heard.accept(handshake.startLine);

        assertEquals(7, handshake.startLine.get("seed").getAsLong());
        assertEquals(seeded, heard.awaitPlacement().get());
    }

    @Test
    public void aTickOnARigCarriesEachRollerServoAndContinuousServoAsItReads() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .onARig(
                        new RigWorld.Readings(
                                List.of(),
                                List.of(),
                                List.of(),
                                List.of(new RigWorld.RollerReading(
                                        Valid.value(MechanismName.of("roller")),
                                        Valid.value(DeviceName.of("roller")),
                                        -12.3456,
                                        1199.9876,
                                        1,
                                        0.0004,
                                        false)),
                                List.of(new RigWorld.ServoReading(
                                        Valid.value(MechanismName.of("wrist")),
                                        Valid.value(DeviceName.of("wrist")),
                                        0,
                                        -29.98765)),
                                List.of(new RigWorld.ContinuousServoReading(
                                        Valid.value(MechanismName.of("spinner")),
                                        Valid.value(DeviceName.of("spinner")),
                                        2400,
                                        90,
                                        123.4567))),
                        List.of())
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        assertEquals(
                "{\"arms\":[],\"lifts\":[],\"switches\":[],\"rollers\":[{\"name\":\"roller\",\"motor\":\"roller\","
                        + "\"deg\":-12.346,\"rpm\":1199.988,\"power\":1.0,\"amps\":0.0,\"busy\":false}],\"servos\":[{\"name\":\"wrist\","
                        + "\"servo\":\"wrist\",\"commandedDeg\":0.0,\"deg\":-29.988}],\"crservos\":[{\"name\":\"spinner\","
                        + "\"servo\":\"spinner\",\"us\":2400.0,\"rpm\":90.0,\"deg\":123.457}],\"drivetrains\":[],\"volts\":12.0,\"loopS\":0.02,\"idled\":[]}",
                heard.ticks.get(0).getAsJsonObject("rig").toString());
    }

    @Test
    public void aTickOnARigCarriesEachLiftAndEachLimitSwitchAsItReads() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .onARig(
                        new RigWorld.Readings(
                                List.of(),
                                List.of(new RigWorld.LiftReading(
                                        Valid.value(MechanismName.of("lift")),
                                        Valid.value(DeviceName.of("lift")),
                                        0.12345,
                                        -0.0567,
                                        -0.5,
                                        1.5,
                                        HardStop.NONE,
                                        true)),
                                List.of(new RigWorld.SwitchReading(
                                        Valid.value(DeviceName.of("liftDown")),
                                        Valid.value(MechanismName.of("lift")),
                                        HardStop.LOWER,
                                        false))),
                        List.of())
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        assertEquals(
                "{\"arms\":[],\"lifts\":[{\"name\":\"lift\",\"motor\":\"lift\",\"m\":0.123,\"mPerS\":-0.057,"
                        + "\"power\":-0.5,\"amps\":1.5,\"stop\":\"none\",\"busy\":true}],\"switches\":[{\"name\":\"liftDown\","
                        + "\"mechanism\":\"lift\",\"at\":\"lower\",\"pressed\":false}],\"rollers\":[],\"servos\":[],"
                        + "\"crservos\":[],\"drivetrains\":[],\"volts\":12.0,\"loopS\":0.02,\"idled\":[]}",
                heard.ticks.get(0).getAsJsonObject("rig").toString());
    }

    @Test
    public void aTickOnARigCarriesEachArmAndTheDevicesIdledAndNoPose() {
        Heard heard = new Heard();
        SimRecording.Tick onARig = SimRecording.Tick.at(0.5, new Pose2d(0, 0, 0), "", new double[0], List.of())
                .onARig(
                        new RigWorld.Readings(
                                List.of(new RigWorld.ArmReading(
                                        Valid.value(MechanismName.of("arm")),
                                        Valid.value(DeviceName.of("arm")),
                                        12.34567,
                                        -45.6789,
                                        0.5,
                                        3.21,
                                        HardStop.NONE,
                                        true)),
                                List.of(),
                                List.of()),
                        List.of("DcMotorEx leftFront"))
                .tick();

        SimRunStream.accept(SimRunStream.tick(onARig), heard);

        JsonObject tick = heard.ticks.get(0);
        assertEquals(0.5, heard.lines.get(0).seconds(), 0);
        assertFalse(tick.has("x"));
        assertFalse(tick.has("mechanisms"));
        assertEquals(
                "{\"arms\":[{\"name\":\"arm\",\"motor\":\"arm\",\"deg\":12.346,\"degPerS\":-45.679,"
                        + "\"power\":0.5,\"amps\":3.21,\"stop\":\"none\",\"busy\":true}],\"lifts\":[],\"switches\":[],"
                        + "\"rollers\":[],\"servos\":[],\"crservos\":[],\"drivetrains\":[],\"volts\":12.0,\"loopS\":0.02,\"idled\":[\"DcMotorEx leftFront\"]}",
                tick.getAsJsonObject("rig").toString());
    }

    @Test
    public void aChildThisBenchCannotReadIsRefusedBeforeItIsPlaced() {
        SimRunStream.WrongProtocol wrong = org.junit.Assert.assertThrows(
                SimRunStream.WrongProtocol.class,
                () -> SimRunStream.handshake(
                        SimRunStream.helloOf(SimRunStream.PROTOCOL + 1),
                        StartPoses.ORIGIN,
                        null,
                        RobotDescription.reginalds()));

        assertEquals(SimRunStream.PROTOCOL + 1, wrong.childProtocol);
    }

    private static RobotDescription hiccuping(double chancePerLoop) {
        return RobotDescription.reginalds()
                .with(Valid.value(Constants.of(java.util.Map.of(Constant.HICCUP_CHANCE, chancePerLoop))));
    }

    @Test
    public void aChildOfThisVersionIsToldTheConstantsTheAdminChanged() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), new Pose2d(12, -7, 1.5), 3L, hiccuping(0.25));

        assertFalse(handshake.message, handshake.refused());
        assertEquals(SimDriverStation.startLine(new Pose2d(12, -7, 1.5), 3L, hiccuping(0.25)), handshake.startLine);
        assertEquals(
                0.25,
                handshake
                        .startLine
                        .getAsJsonObject("constants")
                        .get("hiccup_chance")
                        .getAsDouble(),
                0);
    }

    private static RobotDescription mountedLogoDown() {
        return RobotDescription.of(
                Configuration.reginalds(),
                Valid.value(HubMounting.of(Facing.DOWN, Facing.RIGHT)),
                Constants.defaults(),
                Directions.reginalds());
    }

    @Test
    public void aChildOfThisVersionIsToldTheHubAsTheDescriptionMountsIt() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, mountedLogoDown());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                "DOWN", handshake.startLine.getAsJsonObject("hub").get("logo").getAsString());
    }

    private static RobotDescription intakeReversed() {
        return RobotDescription.reginalds().with(Directions.reginalds().with(Mechanism.INTAKE, true));
    }

    @Test
    public void aChildOfThisVersionIsToldWhichMechanismsTheDescriptionReverses() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, intakeReversed());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                "pushes_out",
                handshake.startLine.getAsJsonObject("directions").get("intake").getAsString());
    }

    private static RobotDescription spinnerReversed() {
        return RobotDescription.reginalds().with(Directions.reginalds().with(Mechanism.SPINNER, true));
    }

    private static RobotDescription quickerRamp() {
        return RobotDescription.reginalds()
                .with(Valid.value(Constants.of(java.util.Map.of(Constant.RAMP_SECONDS_PER_60_DEGREES, 0.1))));
    }

    @Test
    public void aChildOfThisVersionIsToldTheSpindexerAsTheDescriptionHasIt() {
        SimRunStream.Handshake reversed =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, spinnerReversed());
        SimRunStream.Handshake quicker =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, quickerRamp());

        assertFalse(reversed.message, reversed.refused());
        assertEquals(
                "turns_counterclockwise",
                reversed.startLine.getAsJsonObject("directions").get("spinner").getAsString());
        assertFalse(quicker.message, quicker.refused());
    }

    private static RobotDescription intakeRenamed() {
        return Valid.value(Overrides.asked(
                        RobotDescription.reginalds(),
                        List.of(new Overrides.Kept.Known(new Overrides.Edit.Renamed("intake", "intakeMotor")))))
                .description();
    }

    private static RobotDescription intakeRewired() {
        return Valid.value(Overrides.asked(
                        RobotDescription.reginalds(),
                        List.of(new Overrides.Kept.Known(new Overrides.Edit.Wired("intake", EncoderReads.NOTHING)))))
                .description();
    }

    @Test
    public void aChildOfThisVersionIsToldTheNameARenamedDeviceIsCommittedUnder() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, intakeRenamed());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                "intake",
                handshake
                        .startLine
                        .getAsJsonArray("configuration")
                        .get(4)
                        .getAsJsonObject()
                        .get("committed")
                        .getAsString());
    }

    private static RobotDescription frontFlywheelReversed() {
        return RobotDescription.reginalds().with(Directions.reginalds().with(Mechanism.FLYWHEEL_FRONT, true));
    }

    private static RobotDescription heavierBackFlywheel() {
        return RobotDescription.reginalds()
                .with(Valid.value(
                        Constants.of(java.util.Map.of(Constant.FLYWHEEL_BACK_KA_VOLT_SECONDS_SQUARED_PER_TICK, 0.02))));
    }

    @Test
    public void aChildOfThisVersionIsToldTheFlywheelsAsTheDescriptionHasThem() {
        SimRunStream.Handshake reversed =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, frontFlywheelReversed());
        SimRunStream.Handshake heavier =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, heavierBackFlywheel());

        assertFalse(reversed.message, reversed.refused());
        assertEquals(
                "turns_clockwise",
                reversed.startLine
                        .getAsJsonObject("directions")
                        .get("flywheel_front")
                        .getAsString());
        assertFalse(heavier.message, heavier.refused());
    }

    private static RobotDescription steeperLaunch() {
        return RobotDescription.reginalds()
                .with(Valid.value(Constants.of(java.util.Map.of(Constant.LAUNCHER_PITCH_DEGREES, 75.0))));
    }

    @Test
    public void aChildOfThisVersionIsToldTheLaunchersMountingAsTheDescriptionHasIt() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, steeperLaunch());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                75,
                handshake
                        .startLine
                        .getAsJsonObject("constants")
                        .get("launcher_pitch_degrees")
                        .getAsDouble(),
                0);
    }

    private static RobotDescription leftFrontReversed() {
        return RobotDescription.reginalds().with(Directions.reginalds().with(Mechanism.LEFT_FRONT, true));
    }

    @Test
    public void aChildOfThisVersionIsToldTheDriveMotorsDirectionsAsTheDescriptionHasThem() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, leftFrontReversed());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                "{\"left_front\":\"drives_forward\"}",
                handshake.startLine.getAsJsonObject("directions").toString());
    }

    private static RobotDescription parallelDeadWheelReversed() {
        return RobotDescription.reginalds().with(Directions.reginalds().with(Mechanism.PARALLEL_DEAD_WHEEL, true));
    }

    @Test
    public void aChildThatDrivesAndCountsReginaldsWheelsAsBuiltSpeaksProtocolFourteen() {
        assertEquals(14, SimRunStream.DEAD_WHEELS_PROTOCOL);
        assertTrue(SimRunStream.PROTOCOL >= SimRunStream.DEAD_WHEELS_PROTOCOL);
    }

    @Test
    public void aChildOfThisVersionIsToldTheDeadWheelsDirectionsAsTheDescriptionHasThem() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake(SimRunStream.hello(), StartPoses.ORIGIN, null, parallelDeadWheelReversed());

        assertFalse(handshake.message, handshake.refused());
        assertEquals(
                "{\"parallel_dead_wheel\":\"counts_up_going_forward\"}",
                handshake.startLine.getAsJsonObject("directions").toString());
    }

    @Test
    public void aChildFromBeforeReginaldsWheelsAsBuiltIsRefusedWhateverItIsAskedToRunByNameAndToldTheFix() {
        for (int older = SimRunStream.OLDEST_PROTOCOL_READ; older < SimRunStream.DEAD_WHEELS_PROTOCOL; older++) {
            for (RobotDescription description : List.of(
                    RobotDescription.reginalds(),
                    hiccuping(0.25),
                    mountedLogoDown(),
                    intakeReversed(),
                    intakeRenamed(),
                    steeperLaunch(),
                    leftFrontReversed())) {
                SimRunStream.Handshake handshake =
                        SimRunStream.handshake(SimRunStream.helloOf(older), new Pose2d(12, -7, 1.5), 3L, description);

                assertEquals("protocol " + older, Outcome.cannotCount(older), handshake.outcome);
                assertTrue(handshake.outcome, handshake.outcome.startsWith("wrong protocol"));
                assertTrue(handshake.message, handshake.message.contains("protocol " + older));
                assertTrue(
                        handshake.message, handshake.message.contains("protocol " + SimRunStream.DEAD_WHEELS_PROTOCOL));
                assertTrue(handshake.message, handshake.message.contains("dead wheels"));
                assertTrue(handshake.message, handshake.message.contains("Pull develop"));
                assertNull("a refused run is sent nothing", handshake.startLine);
            }
        }
    }

    @Test
    public void aVersionOneChildWhoseFirstLineIsContentIsRefusedAsProtocolOne() {
        SimRunStream.Handshake handshake =
                SimRunStream.handshake("{\"started\":true}", new Pose2d(12, -7, 1.5), 3L, RobotDescription.reginalds());

        assertEquals(Outcome.cannotCount(1), handshake.outcome);
        assertTrue(handshake.message, handshake.message.contains("protocol 1,"));
        assertTrue(handshake.message, handshake.message.contains("Pull develop"));
        assertNull("a refused run is sent nothing", handshake.startLine);
    }
}
