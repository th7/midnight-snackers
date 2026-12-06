package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import org.firstinspires.ftc.teamcode.sim.TinyHttpServer.Response;
import org.firstinspires.ftc.teamcode.simcore.ArmValue;
import org.firstinspires.ftc.teamcode.simcore.Checked;
import org.firstinspires.ftc.teamcode.simcore.Rig;
import org.junit.Test;

public class SimRigsTest {
    private static final Path RIGS = Paths.get("checkout", "TeamCode", "rigs").toAbsolutePath();
    private static final String AN_ARM = "{\n"
            + "  \"format\": 1,\n"
            + "  \"mechanisms\": [\n"
            + "    {\n"
            + "      \"kind\": \"arm\",\n"
            + "      \"name\": \"arm\",\n"
            + "      \"motor\": \"REV HD Hex (bare)\",\n"
            + "      \"motor_name\": \"arm\",\n"
            + "      \"direction\": \"raises\",\n"
            + "      \"gear_ratio\": 60,\n"
            + "      \"mass_kg\": 0.5,\n"
            + "      \"pivot_to_mass_m\": 0.2,\n"
            + "      \"lower_stop_deg\": -30,\n"
            + "      \"upper_stop_deg\": 90,\n"
            + "      \"start_deg\": -30\n"
            + "    }\n"
            + "  ]\n"
            + "}\n";
    private static final String GEARED_40 = "{\"mechanisms\":[{\"kind\":\"arm\",\"name\":\"arm\","
            + "\"motor\":\"REV HD Hex (bare)\",\"motor_name\":\"arm\",\"direction\":\"raises\",\"gear_ratio\":40,"
            + "\"mass_kg\":0.5,\"pivot_to_mass_m\":0.2,\"lower_stop_deg\":-30,\"upper_stop_deg\":90,"
            + "\"start_deg\":-30}]}";
    private static final String GEARED_0 = GEARED_40.replace("\"gear_ratio\":40", "\"gear_ratio\":0");

    private final InMemoryStore store = new InMemoryStore();
    private final SimRigs rigs = new SimRigs(RIGS, store);

    private static JsonObject json(Response response) {
        return new Gson().fromJson(response.body, JsonObject.class);
    }

    private String file(String name) {
        return store.readIfThere(RIGS.resolve(name + ".json"))
                .map(bytes -> new String(bytes, StandardCharsets.UTF_8))
                .orElse("(no file)");
    }

    private static List<String> named(JsonObject listing) {
        List<String> names = new java.util.ArrayList<>();
        for (var rig : listing.getAsJsonArray("rigs")) {
            names.add(rig.getAsJsonObject().get("name").getAsString());
        }
        return names;
    }

    @Test
    public void noRigsAreListedWhereThereIsNoDirectoryOfThem() {
        JsonObject listing = json(rigs.listing());

        assertEquals(List.of(), named(listing));
        assertEquals("rigs", RIGS.getFileName().toString());
    }

    @Test
    public void aCreatedRigIsAFileOfItsOwnHoldingNoMechanismInTheFormatThisSimulatorWrites() {
        Response created = rigs.create("arm-test");

        assertEquals(200, created.status);
        assertEquals("{\n  \"format\": 1,\n  \"mechanisms\": []\n}\n", file("arm-test"));
        assertEquals(List.of("arm-test"), named(json(created)));
    }

    @Test
    public void aRigIsNotCreatedUnderANameAFileCannotHaveOrOneAlreadyTaken() {
        rigs.create("arm-test");

        Response badly = rigs.create("arm test");
        Response again = rigs.create("arm-test");

        assertEquals(400, badly.status);
        assertEquals(
                "a rig's name is 1 to 64 letters, digits, - and _, starting with a letter or digit, not 'arm test'",
                json(badly).get("rule").getAsString());
        assertEquals(400, again.status);
        assertEquals(
                "there is a rig named arm-test already", json(again).get("rule").getAsString());
    }

    @Test
    public void anArmAddedToARigIsSavedIntoItsFileWithEveryValue() {
        rigs.create("arm-test");

        Response added = rigs.add("arm-test", "arm");

        assertEquals(200, added.status);
        assertEquals(AN_ARM, file("arm-test"));
    }

    @Test
    public void aRigSavedWholeIsWrittenAsItWasAsked() {
        rigs.create("arm-test");

        Response saved = rigs.save("arm-test", GEARED_40);

        assertEquals(200, saved.status);
        assertEquals(AN_ARM.replace("\"gear_ratio\": 60", "\"gear_ratio\": 40"), file("arm-test"));
        Rig rig = Valid.value(rigs.rig("arm-test"));
        assertEquals(40, ((Rig.ArmMechanism) rig.mechanisms().get(0)).arm().value(ArmValue.GEAR_RATIO), 0);
    }

    @Test
    public void aRigsConditionsAreSavedWholeInTheFormatThatHoldsThemAndReadBack() {
        rigs.create("arm-test");

        Response saved = rigs.save(
                "arm-test",
                GEARED_40.replace("]}", "],\"conditions\":{\"resistance_ohm\":0.25,\"voltage_sensor\":\"battery\"}}"));

        assertEquals(200, saved.status);
        JsonObject file = new Gson().fromJson(file("arm-test"), JsonObject.class);
        assertEquals(4, file.get("format").getAsInt());
        JsonObject conditions = file.getAsJsonObject("conditions");
        assertEquals("battery", conditions.get("voltage_sensor").getAsString());
        assertEquals(0.25, conditions.get("resistance_ohm").getAsDouble(), 0);
        assertEquals(12, conditions.get("flattest_v").getAsDouble(), 0);
        assertEquals(12, conditions.size());
        Rig rig = Valid.value(rigs.rig("arm-test"));
        assertEquals("battery", rig.conditions().voltageSensor().name());
    }

    @Test
    public void aSaveWhoseConditionsTheCoreRefusesNamesTheRule() {
        rigs.create("arm-test");

        Response refused = rigs.save(
                "arm-test", GEARED_40.replace("]}", "],\"conditions\":{\"flattest_v\":13,\"freshest_v\":12.5}}"));

        assertEquals(400, refused.status);
        assertEquals(
                "conditions: Flattest battery may not be more than freshest battery, not 13.0 V against 12.5 V",
                json(refused).get("rule").getAsString());
    }

    @Test
    public void aSaveTheCoreRefusesNamesTheRuleAndSavesNothing() {
        rigs.create("arm-test");
        rigs.add("arm-test", "arm");

        Response refused = rigs.save("arm-test", GEARED_0);

        assertEquals(400, refused.status);
        assertEquals(
                "mechanism 1 (arm): Gear ratio is from 1.0 to 1000.0 :1, not 0.0",
                json(refused).get("rule").getAsString());
        assertEquals(AN_ARM, file("arm-test"));
    }

    @Test
    public void aSaveOfARigThatIsNotThereIsRefused() {
        Response refused = rigs.save("nowhere", GEARED_40);

        assertEquals(404, refused.status);
        assertEquals("there is no rig named nowhere", json(refused).get("rule").getAsString());
    }

    @Test
    public void aRenamedRigIsTheSameFileUnderItsNewName() {
        rigs.create("arm-test");
        rigs.add("arm-test", "arm");

        Response renamed = rigs.rename("arm-test", "wrist");

        assertEquals(200, renamed.status);
        assertEquals("(no file)", file("arm-test"));
        assertEquals(AN_ARM, file("wrist"));
        assertEquals(List.of("wrist"), named(json(renamed)));
    }

    @Test
    public void aRigIsNotRenamedOverAnotherOrToANameAFileCannotHave() {
        rigs.create("arm-test");
        rigs.create("wrist");

        assertEquals(
                "there is a rig named wrist already",
                json(rigs.rename("arm-test", "wrist")).get("rule").getAsString());
        assertTrue(
                json(rigs.rename("arm-test", "a/b")).get("rule").getAsString().startsWith("a rig's name is"));
        assertEquals(List.of("arm-test", "wrist"), named(json(rigs.listing())));
    }

    @Test
    public void aDeletedRigsFileIsGone() {
        rigs.create("arm-test");

        Response deleted = rigs.delete("arm-test");

        assertEquals(200, deleted.status);
        assertFalse(store.isFile(RIGS.resolve("arm-test.json")));
        assertEquals(List.of(), named(json(deleted)));
    }

    @Test
    public void aFileTheCoreRefusesIsListedNamingTheFileAndTheRuleAndCannotBeRunOn() {
        store.with(RIGS.resolve("newer.json"), "{\"format\": 99, \"mechanisms\": []}".getBytes(StandardCharsets.UTF_8));
        store.with(RIGS.resolve("notes.txt"), "not a rig".getBytes(StandardCharsets.UTF_8));

        JsonObject rig = json(rigs.listing()).getAsJsonArray("rigs").get(0).getAsJsonObject();

        assertEquals(List.of("newer"), named(json(rigs.listing())));
        String said = RIGS.resolve("newer.json")
                + ": this rig is in format 99, newer than the 6 this simulator reads: pull develop";
        assertEquals(said, rig.get("refused").getAsString());
        assertEquals(said, ((Checked.Rejected<Rig>) rigs.rig("newer")).rule());
    }

    @Test
    public void aFileThatIsNotARigsJsonIsRefusedNamingTheRule() {
        store.with(
                RIGS.resolve("odd.json"),
                "{\"format\": 1, \"mechanisms\": [{\"kind\": true}]}".getBytes(StandardCharsets.UTF_8));
        store.with(RIGS.resolve("bare.json"), "[]".getBytes(StandardCharsets.UTF_8));

        assertEquals(
                RIGS.resolve("odd.json") + ": mechanism 1: kind is text or a number, not true",
                ((Checked.Rejected<Rig>) rigs.rig("odd")).rule());
        assertEquals(
                RIGS.resolve("bare.json") + ": a rig is an object of its format and its mechanisms, not []",
                ((Checked.Rejected<Rig>) rigs.rig("bare")).rule());
    }

    @Test
    public void aLiftWithALimitSwitchAtItsLowerStopIsSavedInTheFormatThatHoldsLiftsAndSwitches() {
        rigs.create("lift-test");
        rigs.add("lift-test", "lift");
        String withSwitch = "{\"mechanisms\":[{\"kind\":\"lift\",\"name\":\"lift\",\"motor\":\"REV HD Hex (bare)\","
                + "\"motor_name\":\"lift\",\"direction\":\"raises\",\"lower_switch\":\"liftDown\",\"gear_ratio\":20,"
                + "\"spool_diameter_m\":0.04,\"mass_kg\":1,\"lower_stop_m\":0,\"upper_stop_m\":0.6,\"start_m\":0}]}";

        Response saved = rigs.save("lift-test", withSwitch);

        assertEquals(200, saved.status);
        assertEquals(
                "{\n"
                        + "  \"format\": 2,\n"
                        + "  \"mechanisms\": [\n"
                        + "    {\n"
                        + "      \"kind\": \"lift\",\n"
                        + "      \"name\": \"lift\",\n"
                        + "      \"motor\": \"REV HD Hex (bare)\",\n"
                        + "      \"motor_name\": \"lift\",\n"
                        + "      \"direction\": \"raises\",\n"
                        + "      \"lower_switch\": \"liftDown\",\n"
                        + "      \"gear_ratio\": 20,\n"
                        + "      \"spool_diameter_m\": 0.04,\n"
                        + "      \"mass_kg\": 1,\n"
                        + "      \"lower_stop_m\": 0,\n"
                        + "      \"upper_stop_m\": 0.6,\n"
                        + "      \"start_m\": 0\n"
                        + "    }\n"
                        + "  ]\n"
                        + "}\n",
                file("lift-test"));
        Rig rig = Valid.value(rigs.rig("lift-test"));
        assertEquals(
                "liftDown",
                ((Rig.LiftMechanism) rig.mechanisms().get(0))
                        .switches()
                        .lower()
                        .map(name -> name.name())
                        .orElse("(none)"));
    }

    @Test
    public void theListingSaysTheLiftsValuesAndTheSwitchesAMechanismMayHave() {
        JsonObject lift = json(rigs.listing()).getAsJsonArray("kinds").get(1).getAsJsonObject();

        assertEquals("lift", lift.get("kind").getAsString());
        assertEquals("Lift", lift.get("label").getAsString());
        JsonObject spool = lift.getAsJsonArray("values").get(1).getAsJsonObject();
        assertEquals("spool_diameter_m", spool.get("name").getAsString());
        assertEquals("m", spool.get("unit").getAsString());
        assertEquals("lower_switch", lift.getAsJsonArray("switches").get(0).getAsString());
        assertEquals("upper_switch", lift.getAsJsonArray("switches").get(1).getAsString());
    }

    @Test
    public void theListingSaysEachRigsConditionsAsBuiltOrAsSaved() {
        rigs.create("as-built");
        rigs.create("arm-test");
        rigs.save(
                "arm-test",
                GEARED_40.replace("]}", "],\"conditions\":{\"resistance_ohm\":0.25,\"voltage_sensor\":\"battery\"}}"));

        JsonArray listed = json(rigs.listing()).getAsJsonArray("rigs");

        JsonObject saved = listed.get(0).getAsJsonObject().getAsJsonObject("conditions");
        JsonObject asBuilt = listed.get(1).getAsJsonObject().getAsJsonObject("conditions");
        assertEquals("battery", saved.get("voltage_sensor").getAsString());
        assertEquals(0.25, saved.get("resistance_ohm").getAsDouble(), 0);
        assertEquals("Control Hub", asBuilt.get("voltage_sensor").getAsString());
        assertEquals(0.1, asBuilt.get("resistance_ohm").getAsDouble(), 0);
        assertEquals(13.8, asBuilt.get("freshest_v").getAsDouble(), 0);
        assertEquals(12, asBuilt.size());
    }

    @Test
    public void theListingSaysEachConditionWithItsLabelUnitAndRange() {
        JsonArray conditions = json(rigs.listing()).getAsJsonArray("conditions");

        JsonObject flattest = conditions.get(0).getAsJsonObject();
        assertEquals("flattest_v", flattest.get("name").getAsString());
        assertEquals("Flattest battery", flattest.get("label").getAsString());
        assertEquals("V", flattest.get("unit").getAsString());
        assertEquals(1, flattest.get("least").getAsDouble(), 0);
        assertEquals(20, flattest.get("most").getAsDouble(), 0);
        assertEquals(12, flattest.get("byDefault").getAsDouble(), 0);
        assertEquals(11, conditions.size());
        assertEquals("spread", conditions.get(10).getAsJsonObject().get("name").getAsString());
    }

    @Test
    public void theListingSaysTheConditionsAsBuilt() {
        JsonObject asBuilt = json(rigs.listing()).getAsJsonObject("conditionsAsBuilt");

        assertEquals("Control Hub", asBuilt.get("voltage_sensor").getAsString());
        assertEquals(12, asBuilt.get("flattest_v").getAsDouble(), 0);
        assertEquals(0.02, asBuilt.get("loop_s").getAsDouble(), 0);
        assertEquals(12, asBuilt.size());
    }

    @Test
    public void theListingSaysEachKindsValuesWithTheirLabelsUnitsAndRanges() {
        JsonObject arm = json(rigs.listing()).getAsJsonArray("kinds").get(0).getAsJsonObject();

        assertEquals("arm", arm.get("kind").getAsString());
        assertEquals("Arm", arm.get("label").getAsString());
        JsonObject gear = arm.getAsJsonArray("values").get(0).getAsJsonObject();
        assertEquals("gear_ratio", gear.get("name").getAsString());
        assertEquals("Gear ratio", gear.get("label").getAsString());
        assertEquals(":1", gear.get("unit").getAsString());
        assertEquals(1, gear.get("least").getAsDouble(), 0);
        assertEquals(1000, gear.get("most").getAsDouble(), 0);
        JsonArray motors = arm.getAsJsonArray("motors");
        assertEquals("REV HD Hex (bare)", motors.get(0).getAsString());
        assertEquals("REV Core Hex", motors.get(1).getAsString());
        assertEquals(
                "raises",
                arm.getAsJsonArray("directions")
                        .get(0)
                        .getAsJsonObject()
                        .get("name")
                        .getAsString());
    }

    @Test
    public void theListingSaysAServoHasNoMotorAndNoSwitchAndTurnsEitherWayItsTileDrawsIt() {
        JsonArray kinds = json(rigs.listing()).getAsJsonArray("kinds");
        JsonObject servo = kinds.get(3).getAsJsonObject();
        JsonObject roller = kinds.get(2).getAsJsonObject();

        assertEquals("servo", servo.get("kind").getAsString());
        assertEquals(0, servo.getAsJsonArray("motors").size());
        assertEquals(0, servo.getAsJsonArray("switches").size());
        assertEquals(
                "slew_s_per_60deg",
                servo.getAsJsonArray("values")
                        .get(0)
                        .getAsJsonObject()
                        .get("name")
                        .getAsString());
        assertEquals(
                "counterclockwise",
                servo.getAsJsonArray("directions")
                        .get(0)
                        .getAsJsonObject()
                        .get("name")
                        .getAsString());
        assertEquals("roller", roller.get("kind").getAsString());
        assertEquals(2, roller.getAsJsonArray("motors").size());
        assertEquals(0, roller.getAsJsonArray("switches").size());
        assertEquals(
                "continuous_servo", kinds.get(4).getAsJsonObject().get("kind").getAsString());
    }

    @Test
    public void aMechanismOnFittedValuesIsSavedSayingSoWithThemInTheFormatThatHoldsThem() {
        rigs.create("arm-test");

        Response saved = rigs.save(
                "arm-test",
                GEARED_40.replace(
                        "\"gear_ratio\":40,",
                        "\"runs_on\":\"fitted\",\"ks_volts\":0.5,\"kv_volt_seconds_per_tick\":0.004,"
                                + "\"ka_volt_seconds_squared_per_tick\":0.0001,\"gear_ratio\":40,"));

        assertEquals(200, saved.status);
        JsonObject file = new Gson().fromJson(file("arm-test"), JsonObject.class);
        assertEquals(5, file.get("format").getAsInt());
        JsonObject arm = file.getAsJsonArray("mechanisms").get(0).getAsJsonObject();
        assertEquals("fitted", arm.get("runs_on").getAsString());
        assertEquals(0.5, arm.get("ks_volts").getAsDouble(), 0);
        assertEquals(0.004, arm.get("kv_volt_seconds_per_tick").getAsDouble(), 0);
        assertEquals(0.0001, arm.get("ka_volt_seconds_squared_per_tick").getAsDouble(), 0);

        assertEquals(200, rigs.save("arm-test", GEARED_40).status);
        assertEquals(AN_ARM.replace("\"gear_ratio\": 60", "\"gear_ratio\": 40"), file("arm-test"));
    }

    @Test
    public void aSaveWithAFittedKvOutsideItsRangeNamesTheRuleAndSavesNothing() {
        rigs.create("arm-test");
        rigs.add("arm-test", "arm");

        Response refused = rigs.save(
                "arm-test",
                GEARED_40.replace(
                        "\"gear_ratio\":40,",
                        "\"runs_on\":\"fitted\",\"ks_volts\":0.5,\"kv_volt_seconds_per_tick\":1,"
                                + "\"ka_volt_seconds_squared_per_tick\":0.0001,\"gear_ratio\":40,"));

        assertEquals(400, refused.status);
        assertEquals(
                "mechanism 1 (arm): kV is from 4.0E-4 to 0.2 V s/tick, not 1.0",
                json(refused).get("rule").getAsString());
        assertEquals(AN_ARM, file("arm-test"));
    }

    @Test
    public void theListingSaysTheFittedValuesAMotorizedMechanismMayRunOnWithTheirLabelsUnitsAndRanges() {
        JsonArray kinds = json(rigs.listing()).getAsJsonArray("kinds");
        JsonObject roller = kinds.get(2).getAsJsonObject();
        JsonObject servo = kinds.get(3).getAsJsonObject();

        JsonObject kV = roller.getAsJsonArray("fitted").get(1).getAsJsonObject();
        assertEquals("kv_volt_seconds_per_tick", kV.get("name").getAsString());
        assertEquals("kV", kV.get("label").getAsString());
        assertEquals("V s/tick", kV.get("unit").getAsString());
        assertEquals(0.0004, kV.get("least").getAsDouble(), 0);
        assertEquals(0.2, kV.get("most").getAsDouble(), 0);
        assertEquals(0.004084, kV.get("byDefault").getAsDouble(), 0);
        assertEquals(3, kinds.get(0).getAsJsonObject().getAsJsonArray("fitted").size());
        assertEquals(3, kinds.get(1).getAsJsonObject().getAsJsonArray("fitted").size());
        assertEquals(0, servo.getAsJsonArray("fitted").size());
    }

    @Test
    public void theListingOffersAMecanumWithEachWheelsNameAndWayAndItsOptionalParts() {
        JsonObject mecanum = json(rigs.listing()).getAsJsonArray("kinds").get(5).getAsJsonObject();

        assertEquals("mecanum", mecanum.get("kind").getAsString());
        JsonObject way = mecanum.getAsJsonArray("texts").get(9).getAsJsonObject();
        assertEquals("right_back_direction", way.get("key").getAsString());
        assertEquals("Right back on positive power", way.get("label").getAsString());
        assertEquals("drives_forward", way.get("byDefault").getAsString());
        assertEquals(
                "drives_backward",
                way.getAsJsonArray("options")
                        .get(1)
                        .getAsJsonObject()
                        .get("name")
                        .getAsString());
        JsonObject parallel = mecanum.getAsJsonArray("groups").get(1).getAsJsonObject();
        assertEquals("parallel", parallel.get("key").getAsString());
        assertEquals("Parallel dead wheel", parallel.get("label").getAsString());
        JsonObject port = parallel.getAsJsonArray("texts").get(0).getAsJsonObject();
        assertEquals("parallel_port", port.get("key").getAsString());
        assertEquals("right_back", port.get("byDefaultFrom").getAsString());
        assertEquals(4, port.getAsJsonArray("ports").size());
        assertEquals(
                "parallel_offset_m",
                parallel.getAsJsonArray("values")
                        .get(1)
                        .getAsJsonObject()
                        .get("name")
                        .getAsString());
        assertEquals(6, mecanum.getAsJsonArray("values").size());
    }

    @Test
    public void theListingOffersADrivetrainTheSameFittedValuesAsAnyMotorizedMechanism() {
        JsonArray kinds = json(rigs.listing()).getAsJsonArray("kinds");

        for (int drivetrain : new int[] {5, 6}) {
            JsonArray fitted = kinds.get(drivetrain).getAsJsonObject().getAsJsonArray("fitted");
            assertEquals(3, fitted.size());
            assertEquals("ks_volts", fitted.get(0).getAsJsonObject().get("name").getAsString());
            assertEquals(
                    "ka_volt_seconds_squared_per_tick",
                    fitted.get(2).getAsJsonObject().get("name").getAsString());
        }
    }

    @Test
    public void aDrivetrainOnFittedValuesIsSavedSayingSoWithThemInTheSeventhFormat() {
        rigs.create("drive-test");
        rigs.add("drive-test", "mecanum");
        JsonObject file = new Gson().fromJson(file("drive-test"), JsonObject.class);
        JsonObject mecanum = file.getAsJsonArray("mechanisms").get(0).getAsJsonObject();
        mecanum.addProperty("runs_on", "fitted");
        mecanum.addProperty("ks_volts", 0.99);
        mecanum.addProperty("kv_volt_seconds_per_tick", 0.0057);
        mecanum.addProperty("ka_volt_seconds_squared_per_tick", 0.0022);

        Response saved = rigs.save("drive-test", file.toString());

        assertEquals(200, saved.status);
        JsonObject written = new Gson().fromJson(file("drive-test"), JsonObject.class);
        assertEquals(7, written.get("format").getAsInt());
        JsonObject drivetrain = written.getAsJsonArray("mechanisms").get(0).getAsJsonObject();
        assertEquals("fitted", drivetrain.get("runs_on").getAsString());
        assertEquals(0.99, drivetrain.get("ks_volts").getAsDouble(), 0);
        assertEquals(0.0057, drivetrain.get("kv_volt_seconds_per_tick").getAsDouble(), 0);
        assertEquals(0.0022, drivetrain.get("ka_volt_seconds_squared_per_tick").getAsDouble(), 0);
    }

    @Test
    public void aRigOfferedADrivetrainTakesOneAndRefusesASecondSayingWhy() {
        rigs.create("drive-test");

        Response added = rigs.add("drive-test", "tank");
        Response refused = rigs.add("drive-test", "mecanum");

        assertEquals(200, added.status);
        assertEquals(400, refused.status);
        assertEquals(
                "a rig holds one drivetrain at most, not two: drivetrain and drivetrain2",
                json(refused).get("rule").getAsString());
    }
}
