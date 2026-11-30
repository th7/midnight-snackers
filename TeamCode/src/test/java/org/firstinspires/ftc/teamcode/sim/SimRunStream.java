package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Twist2d;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;
import com.google.gson.JsonSerializer;
import com.google.gson.TypeAdapter;
import com.google.gson.stream.JsonReader;
import com.google.gson.stream.JsonToken;
import com.google.gson.stream.JsonWriter;
import java.io.IOException;
import java.io.StringReader;
import java.io.StringWriter;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import org.firstinspires.ftc.teamcode.simcore.Constants;
import org.firstinspires.ftc.teamcode.simcore.Field;
import org.firstinspires.ftc.teamcode.simcore.Flywheels;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;

public final class SimRunStream {
    public interface Listener {
        void started();

        void tick(TickLine tick);

        void finished(String outcome);
    }

    public static final class Outcome {
        private Outcome() {}

        public static String done() {
            return "done";
        }

        public static String stopped() {
            return "stopped";
        }

        public static String timedOut(double seconds) {
            return String.format("timed out after %.1fs", seconds);
        }

        public static String failed(Throwable e) {
            return "failed: " + e;
        }

        public static String buildFailed() {
            return "build failed";
        }

        public static String wrongProtocol(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol + ", this server " + PROTOCOL;
        }

        public static String cannotPlace(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and cannot place the robot; placing needs " + PLACED_PROTOCOL;
        }

        public static String cannotSeed(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and cannot run a seeded robot; a seed needs " + SEEDED_PROTOCOL;
        }

        public static String cannotTune(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs on the constants it was built with; constants changed in " + SimDescription.FILE
                    + " need " + CONSTANTS_PROTOCOL;
        }

        public static String cannotDescribe(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs on the hub and configuration it was built with; changing them in "
                    + SimDescription.FILE + " needs " + DESCRIPTION_PROTOCOL;
        }

        public static String cannotDirect(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs on the directions it was built with; changing them in " + SimDescription.FILE
                    + " needs " + DIRECTIONS_PROTOCOL;
        }

        public static String cannotSpindex(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs on the spindexer it was built with; changing it in " + SimDescription.FILE
                    + " needs " + SPINDEXER_PROTOCOL;
        }

        public static String cannotRename(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and finds each device by the name it was built with; renaming one in the Robot tab needs "
                    + RENAMED_PROTOCOL;
        }

        public static String cannotLaunch(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs on the flywheels it was built with; changing them in " + SimDescription.FILE
                    + " needs " + LAUNCHER_PROTOCOL;
        }

        public static String cannotMount(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and drops each pollen it feeds; launching it from the launcher in " + SimDescription.FILE
                    + " needs " + LAUNCH_PROTOCOL;
        }

        public static String cannotDrive(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and drives each wheel the way it was built to; reversing a drive motor in "
                    + SimDescription.FILE + " needs " + DRIVE_MOTORS_PROTOCOL;
        }

        public static String cannotCount(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and drives and counts Reginald's wheels the way they were wired before "
                    + DEAD_WHEELS_PROTOCOL + "; Reginald as built needs " + DEAD_WHEELS_PROTOCOL;
        }

        public static String couldNotStartChild() {
            return "could not start the child JVM";
        }

        public static String killed(double seconds, String why) {
            return String.format("killed after %.1fs: %s", seconds, why);
        }

        public static String killedAfterStop(double seconds) {
            return String.format("killed %.1fs after Stop: the op mode did not return", seconds);
        }

        public static String childExited(int code) {
            return "child exited with code " + code;
        }

        public static String noOpModeNamed(String name) {
            return "no op mode named " + name;
        }

        public static String couldNotBuild(String name, Throwable e) {
            return "could not build " + name + ": " + e;
        }

        public static String badDriverStation(String problem) {
            return "could not read the driver station: " + problem;
        }
    }

    public static final class TickLine {
        private final String text;
        private final double seconds;

        private TickLine(String text, double seconds) {
            this.text = text;
            this.seconds = seconds;
        }

        private static TickLine of(String line, JsonObject json) {
            JsonElement t = json.get("t");
            if (!t.isJsonPrimitive() || !t.getAsJsonPrimitive().isNumber()) {
                throw new IllegalArgumentException("a tick's t is its time in seconds, a number: " + line);
            }
            StringWriter text = new StringWriter();
            try {
                JsonWriter writer = new JsonWriter(text);
                writer.setHtmlSafe(true);
                ELEMENT.write(writer, json);
            } catch (IOException | RuntimeException e) {
                throw new IllegalArgumentException("not a tick a browser can read: " + line, e);
            }
            return new TickLine(text.toString(), t.getAsDouble());
        }

        public String text() {
            return text;
        }

        public double seconds() {
            return seconds;
        }

        JsonObject json() {
            return strictly(text);
        }

        public static String array(List<TickLine> ticks) {
            StringBuilder array = new StringBuilder("[");
            for (int i = 0; i < ticks.size(); i++) {
                if (i > 0) {
                    array.append(',');
                }
                array.append(ticks.get(i).text);
            }
            return array.append(']').toString();
        }
    }

    public static final int PROTOCOL = 14;

    public static final int OLDEST_PROTOCOL_READ = 1;

    public static final int PLACED_PROTOCOL = 3;

    public static final int SEEDED_PROTOCOL = 4;

    public static final int CONSTANTS_PROTOCOL = 6;

    public static final int DESCRIPTION_PROTOCOL = 7;

    public static final int DIRECTIONS_PROTOCOL = 8;

    public static final int SPINDEXER_PROTOCOL = 9;

    public static final int RENAMED_PROTOCOL = 10;

    public static final int LAUNCHER_PROTOCOL = 11;

    public static final int LAUNCH_PROTOCOL = 12;

    public static final int DRIVE_MOTORS_PROTOCOL = 13;

    public static final int DEAD_WHEELS_PROTOCOL = 14;

    public static final class WrongProtocol extends RuntimeException {
        public final int childProtocol;

        WrongProtocol(int childProtocol, String message) {
            super(message);
            this.childProtocol = childProtocol;
        }
    }

    private static final Gson GSON = gson();

    private static final TypeAdapter<JsonElement> ELEMENT = new Gson().getAdapter(JsonElement.class);

    private SimRunStream() {}

    public static String hello() {
        return helloOf(PROTOCOL);
    }

    /**
     * What a child speaking that protocol says first. A test of what a bench does with an older
     * child writes its hello with this, so the line it is handed is the line one would print.
     */
    public static String helloOf(int protocol) {
        JsonObject line = new JsonObject();
        line.addProperty("protocol", protocol);
        return GSON.toJson(line);
    }

    public static String afterHello(String firstLine) {
        return protocolOf(firstLine) == 1 ? firstLine : null;
    }

    public static int protocolOf(String firstLine) {
        JsonObject json;
        try {
            json = GSON.fromJson(firstLine, JsonObject.class);
        } catch (RuntimeException e) {
            return 1;
        }
        if (json == null || !json.has("protocol")) {
            return 1;
        }
        int child = json.get("protocol").getAsInt();
        if (child > PROTOCOL) {
            throw new WrongProtocol(
                    child,
                    "the simulator in these sources speaks protocol " + child + " and this server speaks"
                            + " protocol " + PROTOCOL
                            + ": the server is older than the sources. Restart the server from a checkout"
                            + " with the newer code.");
        }
        if (child < OLDEST_PROTOCOL_READ) {
            throw new WrongProtocol(
                    child,
                    "the simulator in these sources speaks protocol " + child + " and this server reads"
                            + " protocol " + OLDEST_PROTOCOL_READ + " to " + PROTOCOL
                            + ": the sources are older than the server."
                            + " Pull develop.");
        }
        return child;
    }

    public static final class Handshake {
        public final int protocol;

        public final String firstContentLine;

        public final JsonObject startLine;

        public final String outcome;

        public final String message;

        private Handshake(int protocol, String firstContentLine, JsonObject startLine, String outcome, String message) {
            this.protocol = protocol;
            this.firstContentLine = firstContentLine;
            this.startLine = startLine;
            this.outcome = outcome;
            this.message = message;
        }

        public boolean refused() {
            return outcome != null;
        }
    }

    public static Handshake handshake(String firstLine, Pose2d start, Long seed, RobotDescription description) {
        Constants constants = description.constants();
        int protocol = protocolOf(firstLine);
        String content = protocol == 1 ? firstLine : null;
        if (seed != null && protocol < SEEDED_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotSeed(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs the exact robot on its own; a seed needs protocol "
                            + SEEDED_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or clear the seed.");
        }
        if (!constants.asBuilt() && protocol < CONSTANTS_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotTune(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs on the constants it was built with, not the ones in "
                            + SimDescription.FILE
                            + " ("
                            + SimConstants.described(constants)
                            + "); they need protocol "
                            + CONSTANTS_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the constants in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!(description.hubAsBuilt() && description.configurationAsBuilt()) && protocol < DESCRIPTION_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotDescribe(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs on the hub and configuration it was built with, not the ones in "
                            + SimDescription.FILE
                            + " ("
                            + SimDescription.described(description.with(Constants.defaults()))
                            + "); they need protocol "
                            + DESCRIPTION_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the hub and configuration in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!description.directionsAsBuilt() && protocol < DIRECTIONS_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotDirect(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs on the directions it was built with, not the ones in "
                            + SimDescription.FILE
                            + " ("
                            + description.directions()
                            + "); they need protocol "
                            + DIRECTIONS_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the directions in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!description.spindexerAsBuilt() && protocol < SPINDEXER_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotSpindex(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs on the spindexer it was built with, not the one in "
                            + SimDescription.FILE
                            + " ("
                            + SimDescription.described(description)
                            + "); it needs protocol "
                            + SPINDEXER_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the spinner's direction"
                            + " and the spindexer's constants in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!description.configuration().committedUnderTheirOwnNames() && protocol < RENAMED_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotRename(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and finds each device by the name it was built with, so it cannot run a robot whose"
                            + " Robot tab renames "
                            + SimDescription.renames(description.configuration())
                            + "; that needs protocol "
                            + RENAMED_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put those names back in the"
                            + " Robot tab.");
        }
        if (!description.launcherAsBuilt() && protocol < LAUNCHER_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotLaunch(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and runs on the flywheels it was built with, not the ones in "
                            + SimDescription.FILE
                            + " ("
                            + SimDescription.described(description)
                            + "); it needs protocol "
                            + LAUNCHER_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the flywheels' directions"
                            + " and the launcher's constants in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!description.launchAsBuilt() && protocol < LAUNCH_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotMount(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and drops each pollen it feeds, so it cannot launch it from the launcher in "
                            + SimDescription.FILE
                            + " ("
                            + SimDescription.described(description)
                            + "); that needs protocol "
                            + LAUNCH_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the launch's constants in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (!description.driveMotorsAsBuilt() && protocol < DRIVE_MOTORS_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotDrive(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + " and drives each wheel the way it was built to, not as "
                            + SimDescription.FILE
                            + " has it ("
                            + SimDescription.described(description)
                            + "); that needs protocol "
                            + DRIVE_MOTORS_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the drive motors'"
                            + " directions in "
                            + SimDescription.FILE
                            + " back as they were built.");
        }
        if (protocol < DEAD_WHEELS_PROTOCOL) {
            return new Handshake(
                    protocol,
                    content,
                    null,
                    Outcome.cannotCount(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which drives Reginald's front wheels forward and back wheels backward on positive"
                            + " power and counts its dead wheels up going forward and left, where Reginald drives"
                            + " and counts them the other way; that needs protocol "
                            + DEAD_WHEELS_PROTOCOL
                            + ": the sources are older than the server. Pull develop.");
        }
        if (protocol >= PLACED_PROTOCOL) {
            return new Handshake(protocol, content, SimDriverStation.startLine(start, seed, description), null, null);
        }
        Twist2d fromOrigin = start.minus(StartPoses.ORIGIN);
        if (Math.hypot(fromOrigin.line.x, fromOrigin.line.y) < 1e-9 && Math.abs(fromOrigin.angle) < 1e-9) {
            return new Handshake(protocol, content, null, null, null);
        }
        return new Handshake(
                protocol,
                content,
                null,
                Outcome.cannotPlace(protocol),
                "the simulator in these sources speaks protocol "
                        + protocol
                        + " and starts the robot at the origin on its own; placing it elsewhere needs protocol "
                        + PLACED_PROTOCOL
                        + ": the sources are older than the server. Pull develop, or place the robot"
                        + " back at the origin.");
    }

    public static String started() {
        JsonObject line = new JsonObject();
        line.addProperty("started", true);
        return GSON.toJson(line);
    }

    public static String tick(SimRecording.Tick tick) {
        return GSON.toJson(tickJson(tick));
    }

    public static String finished(String outcome) {
        JsonObject line = new JsonObject();
        line.addProperty("outcome", outcome);
        return GSON.toJson(line);
    }

    public static void accept(String line, Listener listener) {
        JsonObject json = strictly(line);
        if (json.has("started")) {
            listener.started();
        } else if (json.has("outcome")) {
            listener.finished(json.get("outcome").getAsString());
        } else if (json.has("t") && json.has("x")) {
            listener.tick(TickLine.of(line, json));
        } else {
            throw new IllegalArgumentException("not a line of the run stream: " + line);
        }
    }

    private static JsonObject strictly(String line) {
        try {
            JsonReader reader = new JsonReader(new StringReader(line));
            JsonElement read = ELEMENT.read(reader);
            if (reader.peek() == JsonToken.END_DOCUMENT && read != null && read.isJsonObject()) {
                return read.getAsJsonObject();
            }
        } catch (IOException | RuntimeException e) {
            throw new IllegalArgumentException("not a line of the run stream: " + line, e);
        }
        throw new IllegalArgumentException("not a line of the run stream: " + line);
    }

    public static JsonObject tickJson(SimRecording.Tick tick) {
        JsonObject t = new JsonObject();
        t.add("t", GSON.toJsonTree(tick.seconds));
        t.add("x", GSON.toJsonTree(tick.truePose.position.x));
        t.add("y", GSON.toJsonTree(tick.truePose.position.y));
        t.add("heading", GSON.toJsonTree(tick.truePose.heading.toDouble()));
        t.addProperty("step", tick.step);
        t.add("powers", GSON.toJsonTree(tick.wheelPowers));
        JsonArray packets = new JsonArray();
        for (TelemetryPacket packet : tick.packets) {
            JsonObject p = new JsonObject();
            p.add("data", GSON.toJsonTree(packet).getAsJsonObject().get("data"));
            p.add("ops", GSON.toJsonTree(packet.fieldOverlay().getOperations()));
            packets.add(p);
        }
        t.add("packets", packets);
        JsonObject gamepads = new JsonObject();
        if (tick.gamepad1 != null && !tick.gamepad1.neutral()) {
            gamepads.add("1", tick.gamepad1.toJson());
        }
        if (tick.gamepad2 != null && !tick.gamepad2.neutral()) {
            gamepads.add("2", tick.gamepad2.toJson());
        }
        if (gamepads.size() > 0) {
            t.add("gamepads", gamepads);
        }
        if (tick.pieces != null && tick.pieces.length > 0) {
            t.add("pieces", GSON.toJsonTree(tick.pieces));
        }
        JsonObject scored = new JsonObject();
        for (Map.Entry<String, Integer> entry : new TreeMap<>(tick.scored).entrySet()) {
            if (entry.getValue() > 0) {
                scored.addProperty(entry.getKey(), entry.getValue());
            }
        }
        if (scored.size() > 0) {
            t.add("scored", scored);
        }
        JsonObject tilt = new JsonObject();
        for (Field.Hive hive : SimPlacement.FIELD.hives()) {
            Double leaning = tick.tilt.get(hive.alliance());
            if (leaning != null && leaning != hive.tilt().degrees()) {
                tilt.add(hive.alliance(), GSON.toJsonTree(leaning));
            }
        }
        if (tilt.size() > 0) {
            t.add("tilt", tilt);
        }
        JsonObject mechanisms = new JsonObject();
        mechanisms.addProperty("held", tick.mechanisms.held());
        mechanisms.addProperty("intake", tick.mechanisms.intake().name().toLowerCase(Locale.ROOT));
        JsonObject spinner = new JsonObject();
        spinner.addProperty("way", tick.mechanisms.spinner().way().name().toLowerCase(Locale.ROOT));
        spinner.add("speed", GSON.toJsonTree(tick.mechanisms.spinner().ofFull()));
        spinner.add("turns", GSON.toJsonTree(tick.mechanisms.spinnerTurns()));
        mechanisms.add("spinner", spinner);
        JsonObject ramp = new JsonObject();
        ramp.add("degrees", GSON.toJsonTree(tick.mechanisms.rampDegrees()));
        ramp.addProperty("up", tick.mechanisms.rampUp());
        mechanisms.add("ramp", ramp);
        mechanisms.addProperty("fed", tick.mechanisms.fed());
        mechanisms.addProperty("handing", tick.mechanisms.handing().name().toLowerCase(Locale.ROOT));
        JsonObject flywheels = new JsonObject();
        flywheels.add("front", turning(tick.mechanisms.front()));
        flywheels.add("back", turning(tick.mechanisms.back()));
        flywheels.add("mismatch", GSON.toJsonTree(tick.mechanisms.mismatch()));
        mechanisms.add("flywheels", flywheels);
        JsonObject launcher = new JsonObject();
        launcher.addProperty("launched", tick.mechanisms.launched());
        if (tick.mechanisms.chamber() instanceof SimRecording.Chamber.Holds holds) {
            launcher.addProperty("stays", holds.why().name().toLowerCase(Locale.ROOT));
        }
        mechanisms.add("launcher", launcher);
        t.add("mechanisms", mechanisms);
        return t;
    }

    private static JsonObject turning(Flywheels.Turning turning) {
        JsonObject json = new JsonObject();
        json.addProperty("way", turning.way().name().toLowerCase(Locale.ROOT));
        json.add("rpm", GSON.toJsonTree(turning.rpm()));
        return json;
    }

    private static Gson gson() {
        JsonSerializer<Double> threeDecimals =
                (value, type, context) -> new JsonPrimitive(Math.round(value * 1000) / 1000d);
        return new GsonBuilder()
                .registerTypeAdapter(double.class, threeDecimals)
                .registerTypeAdapter(Double.class, threeDecimals)
                .create();
    }
}
