package org.firstinspires.ftc.teamcode.sim;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonPrimitive;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.firstinspires.ftc.teamcode.sim.TinyHttpServer.Response;
import org.firstinspires.ftc.teamcode.simcore.Checked;
import org.firstinspires.ftc.teamcode.simcore.DriveLayout;
import org.firstinspires.ftc.teamcode.simcore.DrivetrainForm;
import org.firstinspires.ftc.teamcode.simcore.FittedValue;
import org.firstinspires.ftc.teamcode.simcore.MechanismKind;
import org.firstinspires.ftc.teamcode.simcore.MechanismValue;
import org.firstinspires.ftc.teamcode.simcore.RevMotor;
import org.firstinspires.ftc.teamcode.simcore.Rig;
import org.firstinspires.ftc.teamcode.simcore.RigCondition;
import org.firstinspires.ftc.teamcode.simcore.RigFile;
import org.firstinspires.ftc.teamcode.simcore.RigName;

final class SimRigs {
    static final String DIRECTORY = "rigs";
    static final String SUFFIX = ".json";

    private static final Gson PRETTY = new GsonBuilder().setPrettyPrinting().create();
    private static final Gson GSON = new Gson();
    private static final String FORMAT = "format";
    private static final String MECHANISMS = "mechanisms";
    private static final String CONDITIONS = "conditions";
    private static final String RULE = "rule";

    private final Path directory;
    private final Store store;

    SimRigs(Path directory, Store store) {
        this.directory = directory;
        this.store = store;
    }

    Path directory() {
        return directory;
    }

    synchronized Response listing() {
        JsonObject listing = new JsonObject();
        JsonArray rigs = new JsonArray();
        for (String file : store.filesIn(directory)) {
            if (!file.endsWith(SUFFIX)) {
                continue;
            }
            String name = file.substring(0, file.length() - SUFFIX.length());
            JsonObject one = new JsonObject();
            one.addProperty("name", name);
            Checked<Rig> rig = rig(name);
            if (rig instanceof Checked.Rejected<Rig> refused) {
                one.addProperty("refused", refused.rule());
            } else {
                one.add(MECHANISMS, mechanismsJson(Valid.value(rig)));
                one.add(CONDITIONS, entryJson(RigFile.everyCondition(Valid.value(rig))));
            }
            rigs.add(one);
        }
        listing.add("rigs", rigs);
        listing.add("kinds", kindsJson());
        listing.add(CONDITIONS, valuesJson(List.of(RigCondition.values())));
        listing.add("conditionsAsBuilt", entryJson(RigFile.everyCondition(Valid.value(Rig.of(List.of())))));
        return Response.json(GSON.toJson(listing));
    }

    synchronized Checked<Rig> rig(String name) {
        Checked<RigName> named = RigName.of(name);
        if (named instanceof Checked.Rejected<RigName> refused) {
            return Checked.rejected(refused.rule());
        }
        Path file = fileOf(Valid.value(named));
        Optional<byte[]> bytes;
        try {
            bytes = store.readIfThere(file);
        } catch (RuntimeException e) {
            return Checked.rejected(e.getMessage());
        }
        if (bytes.isEmpty()) {
            return Checked.rejected("there is no rig named " + name);
        }
        Checked<Rig> read = read(new String(bytes.get(), StandardCharsets.UTF_8));
        return read.fold(Checked::ok, rule -> Checked.rejected(file + ": " + rule));
    }

    synchronized Response create(String name) {
        Checked<RigName> named = RigName.of(name);
        if (named instanceof Checked.Rejected<RigName> refused) {
            return refused(400, refused.rule());
        }
        Path file = fileOf(Valid.value(named));
        if (store.isFile(file)) {
            return refused(400, "there is a rig named " + name + " already");
        }
        return written(file, Valid.value(Rig.of(List.of())));
    }

    synchronized Response add(String name, String kind) {
        Checked<MechanismKind> known = MechanismKind.named(kind);
        if (known instanceof Checked.Rejected<MechanismKind> refused) {
            return refused(400, refused.rule());
        }
        Checked<Rig> rig = rig(name);
        if (rig instanceof Checked.Rejected<Rig> refused) {
            return refused(missing(name) ? 404 : 400, refused.rule());
        }
        Checked<Rig> added = Valid.value(rig).adding(Valid.value(known));
        if (added instanceof Checked.Rejected<Rig> refused) {
            return refused(400, refused.rule());
        }
        return written(fileOf(Valid.value(RigName.of(name))), Valid.value(added));
    }

    synchronized Response save(String name, String body) {
        Checked<RigName> named = RigName.of(name);
        if (named instanceof Checked.Rejected<RigName> refused) {
            return refused(400, refused.rule());
        }
        Path file = fileOf(Valid.value(named));
        if (!store.isFile(file)) {
            return refused(404, "there is no rig named " + name);
        }
        JsonElement json;
        try {
            json = GSON.fromJson(body == null || body.isBlank() ? "{}" : body, JsonElement.class);
        } catch (JsonParseException e) {
            return refused(400, "a rig is an object of its mechanisms, not " + body);
        }
        if (json == null || !json.isJsonObject()) {
            return refused(400, "a rig is an object of its mechanisms, not " + json);
        }
        JsonObject asked = new JsonObject();
        for (Map.Entry<String, JsonElement> part : json.getAsJsonObject().entrySet()) {
            asked.add(part.getKey(), part.getValue());
        }
        asked.addProperty(FORMAT, RigFile.FORMAT);
        Checked<Rig> rig = read(asked);
        if (rig instanceof Checked.Rejected<Rig> refused) {
            return refused(400, refused.rule());
        }
        return written(file, Valid.value(rig));
    }

    synchronized Response rename(String name, String to) {
        Checked<Rig> rig = rig(name);
        if (rig instanceof Checked.Rejected<Rig> refused) {
            return refused(missing(name) ? 404 : 400, refused.rule());
        }
        Checked<RigName> named = RigName.of(to == null ? "" : to);
        if (named instanceof Checked.Rejected<RigName> refused) {
            return refused(400, refused.rule());
        }
        Path target = fileOf(Valid.value(named));
        if (store.isFile(target)) {
            return refused(400, "there is a rig named " + to + " already");
        }
        Response written = written(target, Valid.value(rig));
        if (written.status != 200) {
            return written;
        }
        return deleted(fileOf(Valid.value(RigName.of(name))));
    }

    synchronized Response delete(String name) {
        Checked<RigName> named = RigName.of(name);
        if (named instanceof Checked.Rejected<RigName> refused) {
            return refused(400, refused.rule());
        }
        Path file = fileOf(Valid.value(named));
        if (!store.isFile(file)) {
            return refused(404, "there is no rig named " + name);
        }
        return deleted(file);
    }

    synchronized Checked<SimDriverStation.Placement.OnARig> placing(String name, Long seed) {
        return RigName.of(name)
                .then(named -> rig(name).map(rig -> new SimDriverStation.Placement.OnARig(named, rig, seed)));
    }

    Response refusedToRun(String name, String rule) {
        return refused(missing(name) ? 404 : 400, rule);
    }

    private boolean missing(String name) {
        Checked<RigName> named = RigName.of(name);
        return named instanceof Checked.Ok<RigName> ok && !store.isFile(fileOf(ok.value()));
    }

    private Response deleted(Path file) {
        try {
            store.delete(file);
        } catch (RuntimeException e) {
            return refused(500, "could not delete " + file + ": " + e.getMessage());
        }
        return listing();
    }

    private Response written(Path file, Rig rig) {
        try {
            store.writeWhole(file, (PRETTY.toJson(fileJson(rig)) + "\n").getBytes(StandardCharsets.UTF_8));
        } catch (RuntimeException e) {
            return refused(500, "could not save " + file + ": " + e.getMessage());
        }
        return listing();
    }

    private Path fileOf(RigName name) {
        return directory.resolve(name.name() + SUFFIX);
    }

    static Checked<Rig> read(String text) {
        JsonElement json;
        try {
            json = GSON.fromJson(text, JsonElement.class);
        } catch (JsonParseException e) {
            return Checked.rejected("a rig is JSON (" + e.getMessage() + ")");
        }
        return read(json);
    }

    static Checked<Rig> read(JsonElement json) {
        if (json == null || !json.isJsonObject()) {
            return Checked.rejected("a rig is an object of its format and its mechanisms, not " + json);
        }
        JsonObject rig = json.getAsJsonObject();
        for (Map.Entry<String, JsonElement> part : rig.entrySet()) {
            String key = part.getKey();
            if (!key.equals(FORMAT) && !key.equals(MECHANISMS) && !key.equals(CONDITIONS)) {
                return Checked.rejected("a rig has a format, its mechanisms and its conditions, and no " + key);
            }
        }
        JsonElement format = rig.get(FORMAT);
        if (format == null
                || !format.isJsonPrimitive()
                || !format.getAsJsonPrimitive().isNumber()) {
            return Checked.rejected("a rig has a format, a number, not " + format);
        }
        JsonElement mechanisms = rig.get(MECHANISMS);
        if (mechanisms == null || !mechanisms.isJsonArray()) {
            return Checked.rejected("a rig's mechanisms are a list, not " + mechanisms);
        }
        List<RigFile.Entry> entries = new ArrayList<>();
        int at = 0;
        for (JsonElement mechanism : mechanisms.getAsJsonArray()) {
            at++;
            if (!mechanism.isJsonObject()) {
                return Checked.rejected(
                        "mechanism " + at + ": a mechanism is an object of its values, not " + mechanism);
            }
            Checked<RigFile.Entry> entry = entry(mechanism.getAsJsonObject());
            if (entry instanceof Checked.Rejected<RigFile.Entry> refused) {
                return Checked.rejected("mechanism " + at + ": " + refused.rule());
            }
            entries.add(Valid.value(entry));
        }
        JsonElement conditions = rig.get(CONDITIONS);
        if (conditions == null) {
            return RigFile.read(format.getAsDouble(), entries);
        }
        if (!conditions.isJsonObject()) {
            return Checked.rejected("a rig's conditions are an object of their values, not " + conditions);
        }
        Checked<RigFile.Entry> entry = entry(conditions.getAsJsonObject());
        if (entry instanceof Checked.Rejected<RigFile.Entry> refused) {
            return Checked.rejected("conditions: " + refused.rule());
        }
        return RigFile.read(format.getAsDouble(), Valid.value(entry), entries);
    }

    private static Checked<RigFile.Entry> entry(JsonObject values) {
        Map<String, String> texts = new LinkedHashMap<>();
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (Map.Entry<String, JsonElement> value : values.entrySet()) {
            JsonElement given = value.getValue();
            if (given.isJsonPrimitive() && given.getAsJsonPrimitive().isNumber()) {
                numbers.put(value.getKey(), given.getAsDouble());
            } else if (given.isJsonPrimitive() && given.getAsJsonPrimitive().isString()) {
                texts.put(value.getKey(), given.getAsString());
            } else {
                return Checked.rejected(value.getKey() + " is text or a number, not " + given);
            }
        }
        return Checked.ok(new RigFile.Entry(texts, numbers));
    }

    static JsonObject fileJson(Rig rig) {
        JsonObject file = new JsonObject();
        file.addProperty(FORMAT, RigFile.formatOf(rig));
        file.add(MECHANISMS, mechanismsJson(rig));
        RigFile.conditions(rig).ifPresent(conditions -> file.add(CONDITIONS, entryJson(conditions)));
        return file;
    }

    private static JsonArray mechanismsJson(Rig rig) {
        JsonArray mechanisms = new JsonArray();
        for (RigFile.Entry entry : RigFile.entries(rig)) {
            mechanisms.add(entryJson(entry));
        }
        return mechanisms;
    }

    private static JsonObject entryJson(RigFile.Entry entry) {
        JsonObject json = new JsonObject();
        entry.texts().forEach(json::addProperty);
        entry.numbers().forEach((name, value) -> json.add(name, number(value)));
        return json;
    }

    private static JsonPrimitive number(double value) {
        if (value == Math.rint(value) && Math.abs(value) < 1e15) {
            return new JsonPrimitive((long) value);
        }
        return new JsonPrimitive(value);
    }

    private static JsonArray kindsJson() {
        JsonArray kinds = new JsonArray();
        for (MechanismKind kind : MechanismKind.values()) {
            JsonObject one = new JsonObject();
            one.addProperty("kind", kind.asked());
            one.addProperty("label", kind.label());
            one.addProperty("says", kind.says());
            one.add("values", valuesJson(kind.settings()));
            JsonArray motors = new JsonArray();
            if (kind.turnedByAMotor()) {
                for (RevMotor motor : RevMotor.values()) {
                    motors.add(motor.label());
                }
            }
            one.add("motors", motors);
            one.add(
                    "fitted",
                    valuesJson(
                            kind.turnedByAMotor() && !kind.drivetrain() ? List.of(FittedValue.values()) : List.of()));
            JsonArray directions = new JsonArray();
            for (MechanismKind.Direction direction : kind.directions()) {
                JsonObject way = new JsonObject();
                way.addProperty("name", direction.asked());
                way.addProperty("says", direction.says());
                directions.add(way);
            }
            one.add("directions", directions);
            one.add("switches", GSON.toJsonTree(kind.stopsAtLimitSwitches() ? RigFile.switchTexts() : List.of()));
            for (DriveLayout layout : DriveLayout.values()) {
                if (layout.kind() == kind) {
                    one.add("texts", textsJson(DrivetrainForm.texts(layout)));
                    JsonArray groups = new JsonArray();
                    for (DrivetrainForm.Group group : DrivetrainForm.groups(layout)) {
                        JsonObject part = new JsonObject();
                        part.addProperty("key", group.key());
                        part.addProperty("label", group.label());
                        part.addProperty("says", group.says());
                        part.add("texts", textsJson(group.texts()));
                        part.add("values", valuesJson(group.values()));
                        groups.add(part);
                    }
                    one.add("groups", groups);
                }
            }
            kinds.add(one);
        }
        return kinds;
    }

    private static JsonArray valuesJson(List<? extends MechanismValue> settings) {
        JsonArray values = new JsonArray();
        for (MechanismValue value : settings) {
            JsonObject described = new JsonObject();
            described.addProperty("name", value.asked());
            described.addProperty("label", value.label());
            described.addProperty("unit", value.unit());
            described.addProperty("says", value.says());
            described.addProperty("least", value.least());
            described.addProperty("most", value.most());
            described.addProperty("byDefault", value.byDefault());
            values.add(described);
        }
        return values;
    }

    private static JsonArray textsJson(List<DrivetrainForm.Text> texts) {
        JsonArray json = new JsonArray();
        for (DrivetrainForm.Text text : texts) {
            JsonObject one = new JsonObject();
            one.addProperty("key", text.key());
            one.addProperty("label", text.label());
            one.addProperty("says", text.says());
            if (text instanceof DrivetrainForm.Text.Named named) {
                one.addProperty("byDefault", named.byDefault());
            } else if (text instanceof DrivetrainForm.Text.Chosen chosen) {
                one.addProperty("byDefault", chosen.byDefault());
                JsonArray options = new JsonArray();
                for (MechanismKind.Direction choice : chosen.choices()) {
                    JsonObject option = new JsonObject();
                    option.addProperty("name", choice.asked());
                    option.addProperty("label", choice.says());
                    options.add(option);
                }
                one.add("options", options);
            } else if (text instanceof DrivetrainForm.Text.Port port) {
                one.addProperty("byDefaultFrom", port.byDefault());
                one.add("ports", GSON.toJsonTree(port.motors()));
            }
            json.add(one);
        }
        return json;
    }

    private static Response refused(int status, String rule) {
        JsonObject refusal = new JsonObject();
        refusal.addProperty(RULE, rule);
        return Response.json(status, GSON.toJson(refusal));
    }
}
