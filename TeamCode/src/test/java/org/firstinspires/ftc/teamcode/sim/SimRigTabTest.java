package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.sim.TestAutos.HangingAuto;
import org.junit.After;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SimRigTabTest {
    private static final Path BROWSER_CHECKS = Paths.get("..", "tools", "browser");
    private static final Path THE_CHECK = BROWSER_CHECKS.resolve("rig.mjs");
    private static final Path WHAT_THE_TAB_IS_ANSWERED = BROWSER_CHECKS.resolve("rig-answers.json");
    private static final String A_TEAMMATES_RIGS = "/home/teammate/midnight-snackers/TeamCode/rigs";

    static final String MISNAMED = "-arm";
    static final String NAMED = "arm-test";
    static final String RENAMED = "wrist";
    static final String GEARED_40 = "{\"mechanisms\":[{\"kind\":\"arm\",\"name\":\"arm\","
            + "\"motor\":\"REV HD Hex (bare)\",\"motor_name\":\"arm\",\"direction\":\"raises\",\"gear_ratio\":40,"
            + "\"mass_kg\":0.5,\"pivot_to_mass_m\":0.2,\"lower_stop_deg\":-30,\"upper_stop_deg\":90,"
            + "\"start_deg\":-30}]}";
    static final String GEARED_0 = GEARED_40.replace("\"gear_ratio\":40", "\"gear_ratio\":0");
    static final String UNPAIRED = GEARED_40.replace("]}", "],\"conditions\":{\"freshest_v\":11.5}}");
    static final String SENSED = GEARED_40.replace("]}", "],\"conditions\":{\"voltage_sensor\":\"battery\"}}");
    static final String SAGGING =
            GEARED_40.replace("]}", "],\"conditions\":{\"voltage_sensor\":\"battery\",\"resistance_ohm\":0.25}}");
    static final String FITTED = GEARED_40.replace(
            "\"start_deg\":-30}",
            "\"start_deg\":-30,\"runs_on\":\"fitted\",\"ks_volts\":2.69,\"kv_volt_seconds_per_tick\":0.004084,"
                    + "\"ka_volt_seconds_squared_per_tick\":0.00386}");
    static final String TOO_FAST =
            FITTED.replace("\"kv_volt_seconds_per_tick\":0.004084", "\"kv_volt_seconds_per_tick\":1");
    static final String EMPTIED = "{\"mechanisms\":[]}";
    static final String LIFT_SWITCHED = "{\"mechanisms\":[{\"kind\":\"lift\",\"name\":\"lift\","
            + "\"motor\":\"REV HD Hex (bare)\",\"motor_name\":\"lift\",\"direction\":\"raises\","
            + "\"lower_switch\":\"liftDown\",\"gear_ratio\":20,\"spool_diameter_m\":0.04,\"mass_kg\":1,"
            + "\"lower_stop_m\":0,\"upper_stop_m\":0.6,\"start_m\":0}]}";
    static final String SERVO_WRIST = "{\"mechanisms\":[{\"kind\":\"servo\",\"name\":\"servo\","
            + "\"servo_name\":\"wrist\",\"direction\":\"counterclockwise\",\"slew_s_per_60deg\":0.168,\"start_deg\":0}]}";
    static final String MECANUM_REVERSED = "{\"mechanisms\":[{\"kind\":\"mecanum\",\"name\":\"drivetrain\","
            + "\"motor\":\"REV HD Hex (bare)\",\"left_front\":\"leftFront\","
            + "\"left_front_direction\":\"drives_backward\",\"right_front\":\"rightFront\","
            + "\"right_front_direction\":\"drives_backward\",\"left_back\":\"leftBack\","
            + "\"left_back_direction\":\"drives_forward\",\"right_back\":\"rightBack\","
            + "\"right_back_direction\":\"drives_backward\",\"gear_ratio\":20,\"wheel_diameter_m\":0.075,"
            + "\"mass_kg\":15,\"track_width_m\":0.35,\"wheelbase_m\":0.3,\"traction_m_s2\":8}]}";
    static final String MECANUM_SENSED = MECANUM_REVERSED.replace(
            "\"traction_m_s2\":8}", "\"traction_m_s2\":8,\"imu\":\"imu\",\"imu_logo\":\"RIGHT\",\"imu_usb\":\"UP\"}");
    static final String MECANUM_ODOMETERED = MECANUM_SENSED.replace(
            "\"imu_usb\":\"UP\"}",
            "\"imu_usb\":\"UP\",\"parallel_port\":\"rightBack\",\"parallel_direction\":\"counts_down\","
                    + "\"parallel_in_per_tick\":0.0005433029,\"parallel_offset_m\":-0.00635}");
    static final String MECANUM_FITTED = MECANUM_ODOMETERED.replace(
            "\"parallel_offset_m\":-0.00635}",
            "\"parallel_offset_m\":-0.00635,\"runs_on\":\"fitted\",\"ks_volts\":2.69,"
                    + "\"kv_volt_seconds_per_tick\":0.004084,\"ka_volt_seconds_squared_per_tick\":0.00386}");
    static final String NEWER = "{\"format\": 99, \"mechanisms\": []}";

    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private final List<SimBench> benches = new ArrayList<>();
    private Path rigs;

    @After
    public void stopBenches() {
        benches.forEach(SimBench::stop);
    }

    private SimBench aBench() throws IOException {
        Path outputDir = folder.newFolder().toPath().resolve("sim");
        rigs = outputDir.resolve(SimRigs.DIRECTORY);
        SimBench bench = new SimBench(SimCatalog.of(HangingAuto.class), null, outputDir, SimBench.Waits.ofTheBench());
        benches.add(bench);
        return bench;
    }

    private static TinyHttpServer.Response asked(SimBench bench, String method, String target, String body) {
        return bench.routes("ada").handle(TinyHttpServer.Request.of(method, target, body));
    }

    private JsonElement answer(SimBench bench, String method, String target, String body) {
        return asATeammateWouldSeeIt(new Gson().fromJson(asked(bench, method, target, body).body, JsonElement.class));
    }

    private JsonElement asATeammateWouldSeeIt(JsonElement said) {
        if (said.isJsonObject()) {
            JsonObject seen = new JsonObject();
            said.getAsJsonObject().entrySet().forEach(e -> seen.add(e.getKey(), asATeammateWouldSeeIt(e.getValue())));
            return seen;
        }
        if (said.isJsonArray()) {
            JsonArray seen = new JsonArray();
            said.getAsJsonArray().forEach(e -> seen.add(asATeammateWouldSeeIt(e)));
            return seen;
        }
        if (said.isJsonPrimitive() && said.getAsJsonPrimitive().isString()) {
            return new JsonPrimitive(said.getAsString()
                    .replace(rigs.toString() + File.separator, A_TEAMMATES_RIGS + "/")
                    .replace(rigs.toString(), A_TEAMMATES_RIGS));
        }
        return said;
    }

    private String whatTheBenchAnswersTheTab() throws IOException {
        SimBench bench = aBench();
        JsonObject answers = new JsonObject();
        answers.add("listing", answer(bench, "GET", "/rigs", ""));
        answers.add("misnamed", answer(bench, "POST", "/rigs?name=" + MISNAMED, ""));
        answers.add("created", answer(bench, "POST", "/rigs?name=" + NAMED, ""));
        answers.add("added", answer(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=arm", ""));
        answers.add("geared", answer(bench, "PUT", "/rigs/" + NAMED, GEARED_40));
        answers.add("refused", answer(bench, "PUT", "/rigs/" + NAMED, GEARED_0));
        answers.add("fitted", answer(bench, "PUT", "/rigs/" + NAMED, FITTED));
        answers.add("tooFast", answer(bench, "PUT", "/rigs/" + NAMED, TOO_FAST));
        asked(bench, "PUT", "/rigs/" + NAMED, GEARED_40);
        answers.add("unpaired", answer(bench, "PUT", "/rigs/" + NAMED, UNPAIRED));
        answers.add("sensed", answer(bench, "PUT", "/rigs/" + NAMED, SENSED));
        answers.add("sagging", answer(bench, "PUT", "/rigs/" + NAMED, SAGGING));
        asked(bench, "PUT", "/rigs/" + NAMED, GEARED_40);
        answers.add("emptied", answer(bench, "PUT", "/rigs/" + NAMED, EMPTIED));
        answers.add("lifted", answer(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=lift", ""));
        answers.add("switched", answer(bench, "PUT", "/rigs/" + NAMED, LIFT_SWITCHED));
        asked(bench, "PUT", "/rigs/" + NAMED, EMPTIED);
        answers.add("servoed", answer(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=servo", ""));
        answers.add("wristed", answer(bench, "PUT", "/rigs/" + NAMED, SERVO_WRIST));
        asked(bench, "PUT", "/rigs/" + NAMED, EMPTIED);
        answers.add("mecanumed", answer(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=mecanum", ""));
        answers.add("reversed", answer(bench, "PUT", "/rigs/" + NAMED, MECANUM_REVERSED));
        answers.add("imued", answer(bench, "PUT", "/rigs/" + NAMED, MECANUM_SENSED));
        answers.add("odometered", answer(bench, "PUT", "/rigs/" + NAMED, MECANUM_ODOMETERED));
        answers.add("driveFitted", answer(bench, "PUT", "/rigs/" + NAMED, MECANUM_FITTED));
        asked(bench, "PUT", "/rigs/" + NAMED, MECANUM_ODOMETERED);
        answers.add("secondDrivetrain", answer(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=tank", ""));
        asked(bench, "PUT", "/rigs/" + NAMED, EMPTIED);
        answers.add("renamed", answer(bench, "POST", "/rigs/" + NAMED + "/rename?to=" + RENAMED, ""));
        answers.add("deleted", answer(bench, "DELETE", "/rigs/" + RENAMED, ""));
        Files.createDirectories(rigs);
        Files.write(rigs.resolve("newer.json"), NEWER.getBytes(StandardCharsets.UTF_8));
        answers.add("unreadable", answer(bench, "GET", "/rigs", ""));
        return new Gson().toJson(answers);
    }

    @Test
    public void aRigCreatedAndGivenAnArmOnTheBenchIsAFileInItsRigsDirectory() throws IOException {
        SimBench bench = aBench();

        assertEquals(200, asked(bench, "POST", "/rigs?name=" + NAMED, "").status);
        assertEquals(200, asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=arm", "").status);
        TinyHttpServer.Response refused = asked(bench, "PUT", "/rigs/" + NAMED, GEARED_0);

        String file = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        assertTrue(file, file.contains("\"motor\": \"REV HD Hex (bare)\""));
        assertTrue(file, file.contains("\"gear_ratio\": 60,"));
        assertTrue(file, file.contains("\"motor_name\": \"arm\""));
        assertEquals(400, refused.status);
        assertTrue(refused.body, refused.body.contains("Gear ratio is from 1.0 to 1000.0 :1, not 0.0"));
    }

    @Test
    public void anArmPutOnFittedValuesFromTheTabIsWrittenInTheFifthFormatAndPutBackOnPhysicalInTheFirst()
            throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=arm", "");
        TinyHttpServer.Response fitted = asked(bench, "PUT", "/rigs/" + NAMED, FITTED);
        String onFittedValues = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        TinyHttpServer.Response tooFast = asked(bench, "PUT", "/rigs/" + NAMED, TOO_FAST);
        asked(bench, "PUT", "/rigs/" + NAMED, GEARED_40);
        String onPhysicalValues = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);

        assertEquals(200, fitted.status);
        assertTrue(onFittedValues, onFittedValues.contains("\"format\": 5"));
        assertTrue(onFittedValues, onFittedValues.contains("\"runs_on\": \"fitted\""));
        assertTrue(onFittedValues, onFittedValues.contains("\"kv_volt_seconds_per_tick\": 0.004084"));
        assertEquals(400, tooFast.status);
        assertTrue(tooFast.body, tooFast.body.contains("kV is from 4.0E-4 to 0.2 V s/tick, not 1.0"));
        assertTrue(onPhysicalValues, onPhysicalValues.contains("\"format\": 1"));
        assertTrue(onPhysicalValues, !onPhysicalValues.contains("runs_on"));
    }

    @Test
    public void aLiftWithALimitSwitchSavedFromTheTabIsWrittenNamingTheSwitch() throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=lift", "");
        TinyHttpServer.Response saved = asked(bench, "PUT", "/rigs/" + NAMED, LIFT_SWITCHED);

        String file = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        assertEquals(200, saved.status);
        assertTrue(file, file.contains("\"kind\": \"lift\""));
        assertTrue(file, file.contains("\"lower_switch\": \"liftDown\""));
    }

    @Test
    public void aServoSavedFromTheTabIsWrittenInTheThirdFormatByTheNameItIsConfiguredAs() throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=servo", "");
        TinyHttpServer.Response saved = asked(bench, "PUT", "/rigs/" + NAMED, SERVO_WRIST);

        String file = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        assertEquals(200, saved.status);
        assertTrue(file, file.contains("\"format\": 3"));
        assertTrue(file, file.contains("\"kind\": \"servo\""));
        assertTrue(file, file.contains("\"servo_name\": \"wrist\""));
    }

    @Test
    public void aRigsConditionsSavedFromTheTabAreWrittenInTheFourthFormatAndAPairTheWrongWayRoundIsRefused()
            throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        TinyHttpServer.Response refused = asked(bench, "PUT", "/rigs/" + NAMED, UNPAIRED);
        TinyHttpServer.Response saved = asked(bench, "PUT", "/rigs/" + NAMED, SAGGING);

        String file = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        assertEquals(400, refused.status);
        assertTrue(refused.body, refused.body.contains("Flattest battery may not be more than freshest battery"));
        assertEquals(200, saved.status);
        assertTrue(file, file.contains("\"format\": 4"));
        assertTrue(file, file.contains("\"voltage_sensor\": \"battery\""));
        assertTrue(file, file.contains("\"resistance_ohm\": 0.25"));
    }

    @Test
    public void aMecanumGivenAnImuAndADeadWheelFromTheTabIsWrittenInTheSixthFormatAndASecondDrivetrainRefused()
            throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=mecanum", "");
        TinyHttpServer.Response saved = asked(bench, "PUT", "/rigs/" + NAMED, MECANUM_ODOMETERED);
        TinyHttpServer.Response second = asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=tank", "");

        String file = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        assertEquals(200, saved.status);
        assertTrue(file, file.contains("\"format\": 6"));
        assertTrue(file, file.contains("\"right_back_direction\": \"drives_backward\""));
        assertTrue(file, file.contains("\"imu_logo\": \"RIGHT\""));
        assertTrue(file, file.contains("\"parallel_port\": \"rightBack\""));
        assertEquals(400, second.status);
        assertTrue(second.body, second.body.contains("a rig holds one drivetrain at most"));
        assertTrue(file, !file.contains("drivetrain2"));
    }

    @Test
    public void aMecanumPutOnFittedValuesFromTheTabIsWrittenInTheSeventhFormatAndPutBackOnPhysicalInTheSixth()
            throws IOException {
        SimBench bench = aBench();

        asked(bench, "POST", "/rigs?name=" + NAMED, "");
        asked(bench, "POST", "/rigs/" + NAMED + "/mechanisms?kind=mecanum", "");
        TinyHttpServer.Response fitted = asked(bench, "PUT", "/rigs/" + NAMED, MECANUM_FITTED);
        String onFittedValues = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);
        asked(bench, "PUT", "/rigs/" + NAMED, MECANUM_ODOMETERED);
        String onPhysicalValues = new String(Files.readAllBytes(rigs.resolve(NAMED + ".json")), StandardCharsets.UTF_8);

        assertEquals(200, fitted.status);
        assertTrue(onFittedValues, onFittedValues.contains("\"format\": 7"));
        assertTrue(onFittedValues, onFittedValues.contains("\"runs_on\": \"fitted\""));
        assertTrue(onFittedValues, onFittedValues.contains("\"ka_volt_seconds_squared_per_tick\": 0.00386"));
        assertTrue(onPhysicalValues, onPhysicalValues.contains("\"format\": 6"));
        assertTrue(onPhysicalValues, !onPhysicalValues.contains("runs_on"));
    }

    @Test
    public void whatTheRigTabsBrowserCheckIsAnsweredIsShapedAsTheBenchAnswersIt() throws IOException {
        String answered = whatTheBenchAnswersTheTab();

        if (Boolean.getBoolean(SimTrace.REGENERATE)) {
            RepoFile.write(WHAT_THE_TAB_IS_ANSWERED, answered.getBytes(StandardCharsets.UTF_8));
            throw new AssertionError("regenerated " + WHAT_THE_TAB_IS_ANSWERED.toAbsolutePath()
                    + ". A run that wrote the answers has not checked them: read the diff, then re-run without -D"
                    + SimTrace.REGENERATE + ".");
        }
        assertTrue(
                "no answers at " + WHAT_THE_TAB_IS_ANSWERED.toAbsolutePath() + " for the Rig tab's check. Write"
                        + " them with:\n  ./gradlew :TeamCode:testDebugUnitTest --rerun -D" + SimTrace.REGENERATE
                        + "=true --tests '*SimRigTabTest*'",
                Files.isRegularFile(WHAT_THE_TAB_IS_ANSWERED));
        JsonElement kept = new Gson()
                .fromJson(
                        new String(Files.readAllBytes(WHAT_THE_TAB_IS_ANSWERED), StandardCharsets.UTF_8),
                        JsonElement.class);
        assertEquals(
                "the answers " + THE_CHECK + " gives the Rig tab are no longer as the bench gives them;"
                        + " regenerate with -D" + SimTrace.REGENERATE + "=true --tests '*SimRigTabTest*'",
                new Gson().fromJson(answered, JsonElement.class),
                kept);
    }

    @Test
    public void theBrowserCheckSendsWhatItsAnswersWereMadeFrom() throws IOException {
        String check = new String(Files.readAllBytes(THE_CHECK), StandardCharsets.UTF_8);

        for (String sent : List.of(
                MISNAMED,
                NAMED,
                RENAMED,
                GEARED_40,
                GEARED_0,
                UNPAIRED,
                SENSED,
                SAGGING,
                EMPTIED,
                LIFT_SWITCHED,
                SERVO_WRIST,
                MECANUM_REVERSED,
                MECANUM_SENSED,
                MECANUM_ODOMETERED,
                MECANUM_FITTED)) {
            assertTrue(THE_CHECK + " expects the tab to send " + sent, check.contains("'" + sent + "'"));
        }
    }
}
