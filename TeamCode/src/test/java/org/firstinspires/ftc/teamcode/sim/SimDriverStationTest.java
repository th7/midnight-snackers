package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.acmerobotics.roadrunner.Pose2d;
import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.firstinspires.ftc.teamcode.sim.SimDriverStation.State;
import org.firstinspires.ftc.teamcode.simcore.Configuration;
import org.firstinspires.ftc.teamcode.simcore.Constant;
import org.firstinspires.ftc.teamcode.simcore.Constants;
import org.firstinspires.ftc.teamcode.simcore.Directions;
import org.firstinspires.ftc.teamcode.simcore.Facing;
import org.firstinspires.ftc.teamcode.simcore.HubMounting;
import org.firstinspires.ftc.teamcode.simcore.Overrides;
import org.firstinspires.ftc.teamcode.simcore.Rig;
import org.firstinspires.ftc.teamcode.simcore.RigName;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.junit.Test;

public class SimDriverStationTest {
    private static Pose2d startOf(SimDriverStation.Placement placement) {
        return ((SimDriverStation.Placement.OnTheField) placement).start();
    }

    private static JsonObject json(String text) {
        return new Gson().fromJson(text, JsonObject.class);
    }

    @Test
    public void aStateAppliedToAGamepadSetsItsFieldsAndTheEdgeDetectionSeesOnePress() {
        Gamepad gamepad = new Gamepad();
        State state = State.fromJson(
                json("{\"cross\": true, \"left_stick_y\": -1, \"right_trigger\": 0.7, \"dpad_left\": true}"));

        state.applyTo(gamepad);

        assertTrue(gamepad.cross);
        assertTrue("cross is the PlayStation name for a", gamepad.a);
        assertTrue(gamepad.dpad_left);
        assertFalse(gamepad.circle);
        assertEquals(-1, gamepad.left_stick_y, 0);
        assertEquals(0, gamepad.left_stick_x, 0);
        assertEquals(0.7, gamepad.right_trigger, 1e-6);
        assertTrue("the loop after the press sees it", gamepad.crossWasPressed());
        assertFalse("and only that loop", gamepad.crossWasPressed());

        state.applyTo(gamepad);
        assertTrue("still held", gamepad.cross);
        assertFalse("holding is not pressing again", gamepad.crossWasPressed());

        State.NEUTRAL.applyTo(gamepad);
        assertFalse(gamepad.cross);
        assertTrue(gamepad.crossWasReleased());
        assertEquals(0, gamepad.left_stick_y, 0);
    }

    @Test
    public void everyPlayStationButtonReachesTheGamepadUnderItsOwnNameAndItsXboxAlias() throws Exception {
        for (String button : State.BUTTONS) {
            Gamepad gamepad = new Gamepad();
            State.fromJson(json("{\"" + button + "\": true}")).applyTo(gamepad);
            assertTrue(button, Gamepad.class.getField(button).getBoolean(gamepad));
            assertTrue(button, Gamepad.class.getField(aliasOf(button)).getBoolean(gamepad));
            for (String other : State.BUTTONS) {
                if (!other.equals(button)) {
                    assertFalse(
                            button + " also pressed " + other,
                            Gamepad.class.getField(other).getBoolean(gamepad));
                }
            }
        }
    }

    private static String aliasOf(String button) {
        switch (button) {
            case "cross":
                return "a";
            case "circle":
                return "b";
            case "square":
                return "x";
            case "triangle":
                return "y";
            case "share":
                return "back";
            case "options":
                return "start";
            case "ps":
                return "guide";
            default:
                return button;
        }
    }

    @Test
    public void jsonRoundTripsAndCarriesOnlyWhatIsNotNeutral() {
        State state = State.fromJson(json("{\"square\": true, \"left_stick_x\": 0.25, \"left_trigger\": 1}"));

        JsonObject out = state.toJson();

        assertEquals(3, out.size());
        assertTrue(out.get("square").getAsBoolean());
        assertEquals(0.25, out.get("left_stick_x").getAsDouble(), 1e-6);
        assertEquals(1, out.get("left_trigger").getAsDouble(), 1e-6);
        assertEquals(state, State.fromJson(out));
        assertEquals(0, State.NEUTRAL.toJson().size());
        assertTrue(State.NEUTRAL.neutral());
        assertFalse(state.neutral());
        assertTrue(
                "neutral inputs are not carried",
                State.fromJson(json("{\"cross\": false, \"left_stick_x\": 0}")).neutral());
    }

    @Test
    public void axesAreClampedAndUnknownInputsAreRefused() {
        State state = State.fromJson(
                json("{\"left_stick_x\": -7, \"right_stick_y\": 3, \"right_trigger\": 2, \"left_trigger\": -1}"));

        assertEquals(-1, state.leftStickX, 0);
        assertEquals(1, state.rightStickY, 0);
        assertEquals(1, state.rightTrigger, 0);
        assertEquals(0, state.leftTrigger, 0);
        IllegalArgumentException e =
                assertThrows(IllegalArgumentException.class, () -> State.fromJson(json("{\"corss\": true}")));
        assertTrue(e.getMessage(), e.getMessage().contains("corss"));
    }

    @Test
    public void theStationHoldsBothGamepadsAndTheStopButton() {
        SimDriverStation station = new SimDriverStation();
        Gamepad one = new Gamepad();
        Gamepad two = new Gamepad();

        station.set(1, State.fromJson(json("{\"triangle\": true}")));
        station.set(2, State.fromJson(json("{\"dpad_up\": true}")));
        station.applyTo(one, two);

        assertTrue(one.triangle);
        assertFalse(one.dpad_up);
        assertTrue(two.dpad_up);
        assertFalse(two.triangle);
        assertEquals(State.fromJson(json("{\"triangle\": true}")), station.state(1));
        assertThrows(IllegalArgumentException.class, () -> station.set(3, State.NEUTRAL));
        assertFalse(station.stopRequested());
        station.stop();
        assertTrue(station.stopRequested());
    }

    @Test
    public void acceptsTheLinesTheChildReadsFromItsParent() {
        SimDriverStation station = new SimDriverStation();

        station.accept(json("{\"gamepad\": 2, \"state\": {\"circle\": true, \"right_stick_x\": 0.5}}"));
        assertTrue(station.state(2).pressed.contains("circle"));
        assertEquals(0.5, station.state(2).rightStickX, 1e-6);
        assertTrue(station.state(1).neutral());
        assertFalse(station.stopRequested());

        station.accept(json("{\"stop\": true}"));
        assertTrue(station.stopRequested());

        IllegalArgumentException e =
                assertThrows(IllegalArgumentException.class, () -> station.accept(json("{\"nonsense\": 1}")));
        assertTrue(e.getMessage(), e.getMessage().contains("nonsense"));
    }

    @Test
    public void theStartLinePlacesTheRobotAndTheRunnerWaitsForIt() throws Exception {
        SimDriverStation station = new SimDriverStation();
        Pose2d placed = new Pose2d(-60, 12, Math.PI / 2);
        JsonObject line = SimDriverStation.startLine(placed);
        assertEquals("{\"start\":{\"x\":-60.0,\"y\":12.0,\"heading\":1.5707963267948966}}", line.toString());
        Thread later = new Thread(() -> {
            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            station.accept(line);
        });
        later.start();

        Optional<Pose2d> start = station.awaitPlacement().map(SimDriverStationTest::startOf);

        assertTrue(start.isPresent());
        assertEquals(-60, start.get().position.x, 0);
        assertEquals(12, start.get().position.y, 0);
        assertEquals(Math.PI / 2, start.get().heading.toDouble(), 1e-9);
        assertFalse(station.stopRequested());
    }

    @Test
    public void aRigStartLinePlacesTheStationOnThatRigAsSavedAndNamed() {
        SimDriverStation station = new SimDriverStation();
        Rig rig = SimRigTest.rigStartingAt(-30);
        RigName name = Valid.value(RigName.of("arm-test"));

        JsonObject line = SimDriverStation.startLine(new SimDriverStation.Placement.OnARig(name, rig));
        station.accept(json(line.toString()));

        assertEquals("arm-test", line.get("rigName").getAsString());
        assertEquals(1, line.getAsJsonObject("rig").get("format").getAsInt());
        assertEquals(Optional.of(new SimDriverStation.Placement.OnARig(name, rig)), station.awaitPlacement());
    }

    @Test
    public void aRigStartLineWhoseRigIsRefusedIsNotADriverStationLineAndSaysTheRule() {
        SimDriverStation station = new SimDriverStation();

        IllegalArgumentException refused = assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(json("{\"rigName\":\"arm-test\",\"rig\":{\"format\":99,\"mechanisms\":[]}}")));

        assertTrue(refused.getMessage(), refused.getMessage().startsWith("not a rig: "));
        assertTrue(refused.getMessage(), refused.getMessage().contains("99"));
    }

    @Test
    public void theStartLineCarriesTheSeedWhenThereIsOne() {
        SimDriverStation station = new SimDriverStation();
        Pose2d placed = new Pose2d(-60, 12, 0);
        JsonObject seeded = SimDriverStation.startLine(placed, 7L, RobotDescription.reginalds());
        assertEquals("{\"start\":{\"x\":-60.0,\"y\":12.0,\"heading\":0.0},\"seed\":7}", seeded.toString());
        assertEquals(
                "no seed, no key",
                SimDriverStation.startLine(placed).toString(),
                SimDriverStation.startLine(placed, null, RobotDescription.reginalds())
                        .toString());

        station.accept(seeded);

        assertEquals(Long.valueOf(7), station.seed());
        assertEquals(-60, startOf(station.awaitPlacement().get()).position.x, 0);
    }

    @Test
    public void theStartLineCarriesTheConstantsThatWereChangedAndOnlyThose() {
        SimDriverStation station = new SimDriverStation();
        Pose2d placed = new Pose2d(-60, 12, 0);
        RobotDescription changed = RobotDescription.reginalds()
                .with(Valid.value(Constants.of(Map.of(Constant.DRAIN_VOLTS_PER_SECOND, 0.05))));
        JsonObject line = SimDriverStation.startLine(placed, 7L, changed);
        assertEquals(
                "{\"start\":{\"x\":-60.0,\"y\":12.0,\"heading\":0.0},\"seed\":7,\"constants\":{\"drain_volts_per_second\":0.05}}",
                line.toString());
        assertEquals(
                "as built, no key",
                SimDriverStation.startLine(placed, 7L, RobotDescription.reginalds())
                        .toString(),
                "{\"start\":{\"x\":-60.0,\"y\":12.0,\"heading\":0.0},\"seed\":7}");

        station.accept(line);

        assertEquals(changed, station.description());
        assertEquals(Long.valueOf(7), station.seed());
    }

    @Test
    public void theStartLineCarriesTheHubAndConfigurationWhenTheyDifferAndTheStationTakesThem() {
        SimDriverStation station = new SimDriverStation();
        RobotDescription differs = RobotDescription.of(
                Valid.value(Configuration.of(List.of(new Configuration.Imu("imu")))),
                Valid.value(HubMounting.of(Facing.DOWN, Facing.RIGHT)),
                Constants.defaults(),
                Directions.reginalds());
        JsonObject line = SimDriverStation.startLine(new Pose2d(-60, 12, 0), null, differs);
        assertEquals(
                "{\"start\":{\"x\":-60.0,\"y\":12.0,\"heading\":0.0},\"hub\":{\"logo\":\"DOWN\",\"usb\":\"RIGHT\"},"
                        + "\"configuration\":[{\"name\":\"imu\",\"kind\":\"imu\"}]}",
                line.toString());

        station.accept(line);

        assertEquals(differs, station.description());
    }

    @Test
    public void theStartLineCarriesTheNameEachRenamedDeviceIsCommittedUnderAndTheStationTakesIt() {
        SimDriverStation station = new SimDriverStation();
        RobotDescription renamed = Valid.value(Overrides.asked(
                        RobotDescription.reginalds(),
                        List.of(
                                new Overrides.Kept.Known(new Overrides.Edit.Renamed("intake", "intakeMotor")),
                                new Overrides.Kept.Known(new Overrides.Edit.Renamed("ramp", "lift")))))
                .description();
        JsonObject line = SimDriverStation.startLine(new Pose2d(-60, 12, 0), null, renamed);
        String said = line.toString();

        assertTrue(
                said,
                said.contains("{\"name\":\"intakeMotor\",\"kind\":\"motor\","
                        + "\"type\":\"REV Robotics UltraPlanetary HD Hex Motor\",\"encoder\":\"own_motor\","
                        + "\"committed\":\"intake\"}"));
        assertTrue(said, said.contains("{\"name\":\"lift\",\"kind\":\"servo\",\"committed\":\"ramp\"}"));
        assertTrue(said, said.contains("{\"name\":\"imu\",\"kind\":\"imu\"}"));

        station.accept(line);

        assertEquals(renamed, station.description());
    }

    @Test
    public void twoDevicesOfAStartLineCommittedUnderOneNameAreRefused() {
        JsonObject line = new Gson()
                .fromJson(
                        "{\"start\":{\"x\":0.0,\"y\":0.0,\"heading\":0.0},\"configuration\":["
                                + "{\"name\":\"lift\",\"kind\":\"servo\",\"committed\":\"ramp\"},"
                                + "{\"name\":\"ramp\",\"kind\":\"servo\"}]}",
                        JsonObject.class);

        IllegalArgumentException refused =
                assertThrows(IllegalArgumentException.class, () -> new SimDriverStation().accept(line));

        assertTrue(refused.getMessage(), refused.getMessage().contains("two devices are committed as 'ramp'"));
    }

    @Test
    public void aStartLineWithoutConstantsIsTheRobotAsBuilt() {
        SimDriverStation station = new SimDriverStation();

        station.accept(SimDriverStation.startLine(new Pose2d(0, 0, 0)));

        assertEquals(RobotDescription.reginalds(), station.description());
    }

    @Test
    public void constantsTheStationCannotTakeAreRefusedSayingWhy() {
        SimDriverStation station = new SimDriverStation();

        IllegalArgumentException unknown = assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(
                        json("{\"start\": {\"x\": 0, \"y\": 0, \"heading\": 0}, \"constants\": {\"gravity\": 1}}")));
        assertTrue(unknown.getMessage(), unknown.getMessage().contains("'gravity'"));
        IllegalArgumentException outOfRange = assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(
                        json(
                                "{\"start\": {\"x\": 0, \"y\": 0, \"heading\": 0}, \"constants\": {\"drain_volts_per_second\": 5}}")));
        assertTrue(outOfRange.getMessage(), outOfRange.getMessage().contains("Drain"));
        assertFalse("not placed by a line it refused", station.stopRequested());
    }

    @Test
    public void aStartLineWithoutASeedIsTheExactRobot() {
        SimDriverStation station = new SimDriverStation();

        station.accept(SimDriverStation.startLine(new Pose2d(0, 0, 0)));

        assertNull(station.seed());
    }

    @Test
    public void aSeedThatIsNotAWholeNumberIsRefusedByName() {
        SimDriverStation station = new SimDriverStation();

        IllegalArgumentException e = assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(json("{\"start\": {\"x\": 0, \"y\": 0, \"heading\": 0}, \"seed\": \"lucky\"}")));
        assertTrue(e.getMessage(), e.getMessage().contains("lucky"));
        assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(json("{\"start\": {\"x\": 0, \"y\": 0, \"heading\": 0}, \"seed\": 1.5}")));
    }

    @Test
    public void stopBeforePlacementEndsTheWaitWithNoPose() throws Exception {
        SimDriverStation station = new SimDriverStation();
        station.accept(json("{\"stop\": true}"));

        assertFalse(station.awaitPlacement().isPresent());
    }

    @Test
    public void aStartLineThatIsNotAPoseIsRefusedByName() {
        SimDriverStation station = new SimDriverStation();

        IllegalArgumentException missing = assertThrows(
                IllegalArgumentException.class, () -> station.accept(json("{\"start\": {\"x\": 1, \"y\": 2}}")));
        assertTrue(missing.getMessage(), missing.getMessage().contains("heading"));
        IllegalArgumentException notANumber = assertThrows(
                IllegalArgumentException.class,
                () -> station.accept(json("{\"start\": {\"x\": \"far\", \"y\": 2, \"heading\": 0}}")));
        assertTrue(notANumber.getMessage(), notANumber.getMessage().contains("far"));
        assertThrows(IllegalArgumentException.class, () -> station.accept(json("{\"start\": 7}")));
    }
}
