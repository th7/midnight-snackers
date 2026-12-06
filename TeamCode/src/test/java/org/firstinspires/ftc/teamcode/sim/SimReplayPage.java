package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.roadrunner.Pose2d;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonNull;
import com.google.gson.JsonObject;
import com.google.gson.stream.JsonWriter;
import java.io.IOException;
import java.io.InputStream;
import java.io.StringWriter;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;

public final class SimReplayPage {
    public interface Source {
        String name();

        String kind();

        String ticksJson(int from);

        String outcome();

        /**
         * The match the run is, for its page: a game's period and where its drivers stand, or JSON's
         * null for a run that is not one.
         */
        JsonElement match();

        /** What differed from the robot as built when the run was made, or "as built". */
        String madeOn();

        Optional<SimDriverStation.Placement.OnARig> rig();
    }

    private static final String TEMPLATE = "replay.html";

    private static final String RIG_TEMPLATE = "rig-run.html";

    private static final String GAMEPAD = "gamepad.html";

    private static final Gson GSON = new GsonBuilder().serializeNulls().create();

    private SimReplayPage() {}

    public static void write(Source run, Path page) {
        String html = written(run);
        try {
            Files.createDirectories(page.toAbsolutePath().getParent());
            Files.write(page, html.getBytes(StandardCharsets.UTF_8));
        } catch (IOException e) {
            throw new UncheckedIOException("could not write replay page " + page, e);
        }
    }

    public static String written(Source run) {
        JsonObject root = root(run.name(), run.kind(), false);
        root.addProperty("outcome", run.outcome());
        root.add("match", run.match());
        root.addProperty("madeOn", run.madeOn());
        root.add("ticks", GSON.fromJson(run.ticksJson(0), JsonArray.class));
        if (run.rig().isPresent()) {
            return onARig(run.name(), root, run.rig().get());
        }
        return fill(run.name(), root, Optional.empty());
    }

    public static String live(Source run, String assetsUnder, boolean awaited) {
        JsonObject root = root(run.name(), run.kind(), true);
        root.addProperty("awaited", awaited);
        root.addProperty("outcome", (String) null);
        root.add("match", run.match());
        root.addProperty("madeOn", run.madeOn());
        root.add("ticks", new JsonArray());
        if (run.rig().isPresent()) {
            return onARig(run.name(), root, run.rig().get());
        }
        return fill(run.name(), root, Optional.of(assetsUnder));
    }

    public static String placement(String opMode, String kind, Pose2d start) {
        JsonObject root = root(opMode, kind, false);
        root.addProperty("outcome", (String) null);
        root.add("match", JsonNull.INSTANCE);
        root.add("ticks", new JsonArray());
        root.add("placing", StartPoses.toJson(start));
        return fill(opMode, root, Optional.empty());
    }

    private static JsonObject root(String name, String kind, boolean live) {
        JsonObject root = new JsonObject();
        root.addProperty("name", name);
        root.addProperty("kind", kind);
        root.addProperty("live", live);
        return root;
    }

    private static String fill(String title, JsonObject root, Optional<String> assetsUnder) {
        return template(TEMPLATE)
                .replace(
                        "__IMPORTMAP__",
                        assetsUnder.map(SimReplayPage::importMap).orElse(""))
                .replace("__ASSETS__", assetsUnder.map(GSON::toJson).orElse("null"))
                .replace("__TITLE__", title)
                .replace("__FIELD_IN__", String.valueOf(SimPlacement.FIELD_SIZE_IN))
                .replace("__ROBOT_IN__", String.valueOf(SimPlacement.ROBOT_SIZE_IN))
                .replace("__WALL_IN__", String.valueOf(SimPlacement.WALL_HEIGHT_IN))
                .replace("__FIELD__", GSON.toJson(SimPlacement.FIELD_JSON))
                .replace("__DATA__", GSON.toJson(root));
    }

    private static String onARig(String title, JsonObject root, SimDriverStation.Placement.OnARig placed) {
        JsonObject rig = new JsonObject();
        rig.addProperty("name", placed.name().name());
        rig.add("file", SimRigs.fileJson(placed.rig()));
        if (placed.seed() != null) {
            rig.addProperty("seed", placed.seed());
        }
        root.add("rig", rig);
        return template(RIG_TEMPLATE).replace("__TITLE__", title).replace("__DATA__", GSON.toJson(root));
    }

    private static String importMap(String assetsUnder) {
        return "<script type=\"importmap\">\n{\"imports\": {\"three\": \"" + assetsUnder
                + "vendor/three.module.min.js\", \"three/addons/\": \"" + assetsUnder + "vendor/jsm/\"}}\n</script>";
    }

    public static String update(Source run, int from) {
        StringWriter text = new StringWriter();
        try (JsonWriter json = GSON.newJsonWriter(text)) {
            json.beginObject();
            json.name("outcome").value(run.outcome());
            json.name("ticks").jsonValue(run.ticksJson(from));
            json.endObject();
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        return text.toString();
    }

    private static String template(String name) {
        return resource(name).replace("__GAMEPAD__", resource(GAMEPAD));
    }

    private static String resource(String name) {
        try (InputStream in = SimReplayPage.class.getResourceAsStream(name)) {
            if (in == null) {
                throw new IllegalStateException(
                        "missing resource " + name + " next to " + SimReplayPage.class.getName());
            }
            return new String(in.readAllBytes(), StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }
}
