package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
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
import org.firstinspires.ftc.teamcode.simcore.Field;
import org.firstinspires.ftc.teamcode.simcore.Flywheels;
import org.firstinspires.ftc.teamcode.simcore.RigFile;
import org.firstinspires.ftc.teamcode.simcore.RigWorld;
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

        public static String cannotCount(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and drives and counts Reginald's wheels the way they were wired before "
                    + DEAD_WHEELS_PROTOCOL + "; Reginald as built needs " + DEAD_WHEELS_PROTOCOL;
        }

        public static String cannotRunOnARig(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol + " and cannot run on a rig; a rig needs "
                    + RIG_PROTOCOL;
        }

        public static String cannotRunALiftOrSwitch(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and cannot run a rig with a lift or a limit switch; that needs " + LIFT_PROTOCOL;
        }

        public static String cannotRunARollerOrServo(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and cannot run a rig with a roller or a servo; that needs " + SERVO_PROTOCOL;
        }

        public static String cannotRunConditionsOrASeed(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs only the exact rig on a steady battery and loop; a rig on a seed or with its"
                    + " conditions changed needs " + CONDITIONS_PROTOCOL;
        }

        public static String cannotRunFittedValues(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs a rig's mechanisms on their physical values only; a mechanism on fitted values needs "
                    + FITTED_PROTOCOL;
        }

        public static String cannotRunADrivetrain(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and cannot run a rig with a drivetrain; that needs " + DRIVETRAIN_PROTOCOL;
        }

        public static String cannotRunAFittedDrivetrain(int childProtocol) {
            return "wrong protocol: the simulator speaks " + childProtocol
                    + " and runs a rig's drivetrain on its physical values only; a drivetrain on fitted values needs "
                    + FITTED_DRIVETRAIN_PROTOCOL;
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

    public static final int PROTOCOL = 21;

    public static final int OLDEST_PROTOCOL_READ = 1;

    public static final int DEAD_WHEELS_PROTOCOL = 14;

    public static final int RIG_PROTOCOL = 15;

    public static final int LIFT_PROTOCOL = 16;

    public static final int SERVO_PROTOCOL = 17;

    public static final int CONDITIONS_PROTOCOL = 18;

    public static final int FITTED_PROTOCOL = 19;
    public static final int DRIVETRAIN_PROTOCOL = 20;
    public static final int FITTED_DRIVETRAIN_PROTOCOL = 21;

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

        public final JsonObject startLine;

        public final String outcome;

        public final String message;

        private Handshake(int protocol, JsonObject startLine, String outcome, String message) {
            this.protocol = protocol;
            this.startLine = startLine;
            this.outcome = outcome;
            this.message = message;
        }

        public boolean refused() {
            return outcome != null;
        }
    }

    public static Handshake handshake(String firstLine, Pose2d start, Long seed, RobotDescription description) {
        return handshake(firstLine, new SimDriverStation.Placement.OnTheField(start, seed, description));
    }

    public static Handshake handshake(String firstLine, SimDriverStation.Placement placement) {
        int protocol = protocolOf(firstLine);
        if (placement instanceof SimDriverStation.Placement.OnARig && protocol < RIG_PROTOCOL) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunOnARig(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs an op mode only on the field; running one on a rig needs protocol "
                            + RIG_PROTOCOL
                            + ": the sources are older than the server. Pull develop.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig drivetrainRig
                && protocol < DRIVETRAIN_PROTOCOL
                && RigFile.formatOf(drivetrainRig.rig()) >= RigFile.DRIVETRAIN_FORMAT) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunADrivetrain(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs a rig without a drivetrain; this rig has one, which needs protocol "
                            + DRIVETRAIN_PROTOCOL
                            + ": the sources are older than the server. Pull develop.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig fittedDrivetrainRig
                && protocol < FITTED_DRIVETRAIN_PROTOCOL
                && RigFile.formatOf(fittedDrivetrainRig.rig()) >= RigFile.FITTED_DRIVETRAIN_FORMAT) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunAFittedDrivetrain(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs a rig's drivetrain on its physical values only; this rig runs its"
                            + " drivetrain on fitted kS, kV and kA, which needs protocol "
                            + FITTED_DRIVETRAIN_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the rig's drivetrain"
                            + " back on physical values.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig onARig
                && protocol < FITTED_PROTOCOL
                && RigFile.formatOf(onARig.rig()) >= RigFile.FITTED_FORMAT) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunFittedValues(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs a rig's motorized mechanisms on their physical values only; this rig runs"
                            + " one on fitted kS, kV and kA, which needs protocol "
                            + FITTED_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or put the rig's mechanisms"
                            + " back on physical values.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig onARig
                && protocol < CONDITIONS_PROTOCOL
                && (onARig.seed() != null || !onARig.rig().conditions().asBuilt())) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunConditionsOrASeed(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs only the exact rig on a steady 12 V and 20 ms loop; this run is on a seed"
                            + " or its rig's conditions are changed, which needs protocol "
                            + CONDITIONS_PROTOCOL
                            + ": the sources are older than the server. Pull develop, or run on a blank seed with"
                            + " the rig's conditions as built.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig onARig
                && protocol < SERVO_PROTOCOL
                && RigFile.formatOf(onARig.rig()) > RigFile.LIFTS_FORMAT) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunARollerOrServo(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs a rig of arms and lifts only; this rig has a roller or a servo, which"
                            + " needs protocol "
                            + SERVO_PROTOCOL
                            + ": the sources are older than the server. Pull develop.");
        }
        if (placement instanceof SimDriverStation.Placement.OnARig onARig
                && protocol < LIFT_PROTOCOL
                && RigFile.formatOf(onARig.rig()) > RigFile.ARMS_ONLY_FORMAT) {
            return new Handshake(
                    protocol,
                    null,
                    Outcome.cannotRunALiftOrSwitch(protocol),
                    "the simulator in these sources speaks protocol "
                            + protocol
                            + ", which runs a rig of arms only; this rig has a lift or a limit switch, which needs"
                            + " protocol "
                            + LIFT_PROTOCOL
                            + ": the sources are older than the server. Pull develop.");
        }
        if (protocol < DEAD_WHEELS_PROTOCOL) {
            return new Handshake(
                    protocol,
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
        return new Handshake(protocol, SimDriverStation.startLine(placement), null, null);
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
        } else if (json.has("t") && (json.has("x") || json.has("rig"))) {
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
        if (tick.where instanceof SimRecording.Where.OnARig onARig) {
            return rigTickJson(tick, onARig);
        }
        JsonObject t = new JsonObject();
        t.add("t", GSON.toJsonTree(tick.seconds));
        t.add("x", GSON.toJsonTree(tick.truePose.position.x));
        t.add("y", GSON.toJsonTree(tick.truePose.position.y));
        t.add("heading", GSON.toJsonTree(tick.truePose.heading.toDouble()));
        t.addProperty("step", tick.step);
        t.add("powers", GSON.toJsonTree(tick.wheelPowers));
        t.add("packets", packetsJson(tick.packets));
        addGamepads(t, tick);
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

    private static void addGamepads(JsonObject t, SimRecording.Tick tick) {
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
    }

    private static JsonObject rigTickJson(SimRecording.Tick tick, SimRecording.Where.OnARig onARig) {
        JsonObject t = new JsonObject();
        t.add("t", GSON.toJsonTree(tick.seconds));
        t.addProperty("step", tick.step);
        t.add("packets", packetsJson(tick.packets));
        addGamepads(t, tick);
        JsonObject rig = new JsonObject();
        JsonArray arms = new JsonArray();
        for (RigWorld.ArmReading reading : onARig.readings().arms()) {
            JsonObject arm = new JsonObject();
            arm.addProperty("name", reading.name().name());
            arm.addProperty("motor", reading.motor().name());
            arm.add("deg", GSON.toJsonTree(reading.degrees()));
            arm.add("degPerS", GSON.toJsonTree(reading.degreesPerSecond()));
            arm.add("power", GSON.toJsonTree(reading.power()));
            arm.add("amps", GSON.toJsonTree(reading.amps()));
            arm.addProperty("stop", reading.stop().name().toLowerCase(Locale.ROOT));
            arm.addProperty("busy", reading.busy());
            arms.add(arm);
        }
        rig.add("arms", arms);
        JsonArray lifts = new JsonArray();
        for (RigWorld.LiftReading reading : onARig.readings().lifts()) {
            JsonObject lift = new JsonObject();
            lift.addProperty("name", reading.name().name());
            lift.addProperty("motor", reading.motor().name());
            lift.add("m", GSON.toJsonTree(reading.metres()));
            lift.add("mPerS", GSON.toJsonTree(reading.metresPerSecond()));
            lift.add("power", GSON.toJsonTree(reading.power()));
            lift.add("amps", GSON.toJsonTree(reading.amps()));
            lift.addProperty("stop", reading.stop().name().toLowerCase(Locale.ROOT));
            lift.addProperty("busy", reading.busy());
            lifts.add(lift);
        }
        rig.add("lifts", lifts);
        JsonArray switches = new JsonArray();
        for (RigWorld.SwitchReading reading : onARig.readings().switches()) {
            JsonObject one = new JsonObject();
            one.addProperty("name", reading.name().name());
            one.addProperty("mechanism", reading.mechanism().name());
            one.addProperty("at", reading.at().name().toLowerCase(Locale.ROOT));
            one.addProperty("pressed", reading.pressed());
            switches.add(one);
        }
        rig.add("switches", switches);
        JsonArray rollers = new JsonArray();
        for (RigWorld.RollerReading reading : onARig.readings().rollers()) {
            JsonObject roller = new JsonObject();
            roller.addProperty("name", reading.name().name());
            roller.addProperty("motor", reading.motor().name());
            roller.add("deg", GSON.toJsonTree(reading.degrees()));
            roller.add("rpm", GSON.toJsonTree(reading.rpm()));
            roller.add("power", GSON.toJsonTree(reading.power()));
            roller.add("amps", GSON.toJsonTree(reading.amps()));
            roller.addProperty("busy", reading.busy());
            rollers.add(roller);
        }
        rig.add("rollers", rollers);
        JsonArray servos = new JsonArray();
        for (RigWorld.ServoReading reading : onARig.readings().servos()) {
            JsonObject servo = new JsonObject();
            servo.addProperty("name", reading.name().name());
            servo.addProperty("servo", reading.servo().name());
            servo.add("commandedDeg", GSON.toJsonTree(reading.commandedDegrees()));
            servo.add("deg", GSON.toJsonTree(reading.degrees()));
            servos.add(servo);
        }
        rig.add("servos", servos);
        JsonArray crservos = new JsonArray();
        for (RigWorld.ContinuousServoReading reading : onARig.readings().continuousServos()) {
            JsonObject servo = new JsonObject();
            servo.addProperty("name", reading.name().name());
            servo.addProperty("servo", reading.servo().name());
            servo.add("us", GSON.toJsonTree(reading.pulse()));
            servo.add("rpm", GSON.toJsonTree(reading.rpm()));
            servo.add("deg", GSON.toJsonTree(reading.degrees()));
            crservos.add(servo);
        }
        rig.add("crservos", crservos);
        JsonArray drivetrains = new JsonArray();
        for (RigWorld.DrivetrainReading reading : onARig.readings().drivetrains()) {
            JsonObject drivetrain = new JsonObject();
            drivetrain.addProperty("name", reading.name().name());
            drivetrain.addProperty("kind", reading.layout().kind().asked());
            drivetrain.add("x", GSON.toJsonTree(reading.x()));
            drivetrain.add("y", GSON.toJsonTree(reading.y()));
            drivetrain.add("headingDeg", GSON.toJsonTree(reading.headingDegrees()));
            drivetrain.add("forward", GSON.toJsonTree(reading.forward()));
            drivetrain.add("left", GSON.toJsonTree(reading.left()));
            drivetrain.add("degPerS", GSON.toJsonTree(reading.degreesPerSecond()));
            JsonArray motors = new JsonArray();
            for (RigWorld.DriveMotorReading motor : reading.motors()) {
                JsonObject one = new JsonObject();
                one.addProperty("name", motor.name().name());
                one.addProperty("slot", motor.slot().asked());
                one.add("power", GSON.toJsonTree(motor.power()));
                one.add("amps", GSON.toJsonTree(motor.amps()));
                one.addProperty("busy", motor.busy());
                motors.add(one);
            }
            drivetrain.add("motors", motors);
            drivetrains.add(drivetrain);
        }
        rig.add("drivetrains", drivetrains);
        rig.add("volts", GSON.toJsonTree(onARig.readings().volts()));
        rig.add("loopS", GSON.toJsonTree(onARig.readings().loopSeconds()));
        rig.add("idled", GSON.toJsonTree(onARig.idled()));
        t.add("rig", rig);
        return t;
    }

    private static JsonArray packetsJson(List<TelemetryPacket> packets) {
        JsonArray json = new JsonArray();
        for (TelemetryPacket packet : packets) {
            JsonObject p = new JsonObject();
            p.add("data", GSON.toJsonTree(packet).getAsJsonObject().get("data"));
            p.add("ops", GSON.toJsonTree(packet.fieldOverlay().getOperations()));
            json.add(p);
        }
        return json;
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
