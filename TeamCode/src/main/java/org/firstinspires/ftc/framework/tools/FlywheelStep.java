package org.firstinspires.ftc.framework.tools;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.OptionalDouble;
import java.util.function.LongSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

@TeleOp(name = "Flywheel step", group = "Measure")
public class FlywheelStep extends com.qualcomm.robotcore.eventloop.opmode.OpMode {
    public static final List<StepPlan.Phase> PHASES = List.of(
            new StepPlan.Step(1200, 10), new StepPlan.Coast(10), new StepPlan.Step(1800, 10), new StepPlan.Coast(10));
    public static final double TICKS_PER_TURN = 28;
    public static final double SETTLED_FRACTION = 0.02;
    public static final String FRONT = "flywheelFront";
    public static final String BACK = "flywheelBack";
    public static final String HEADER =
            "seconds,front_ticks_per_second,back_ticks_per_second,front_amps,back_amps,battery_volts,target_ticks_per_second";

    private record PhaseResponse(
            int index, StepPlan.Phase phase, double startedAt, StepResponse front, StepResponse back) {}

    private enum State {
        WAITING,
        RECORDING,
        DONE
    }

    private final LongSupplier nanoClock;
    private final Supplier<File> saveTo;
    private final StringBuilder rows = new StringBuilder();
    private final StepPlan plan = new StepPlan(PHASES);
    private final List<PhaseResponse> responses = new ArrayList<>();
    private DcMotorEx front;
    private DcMotorEx back;
    private VoltageSensor battery;
    private PIDFCoefficients frontGains;
    private PIDFCoefficients backGains;
    private State state = State.WAITING;
    private boolean bothAtRest = true;
    private long startedAt;
    private double voltsAtStart;
    private double lastSeconds;
    private double lastVolts;
    private int samples;
    private List<String> summary = List.of();

    public FlywheelStep() {
        this(System::nanoTime, () -> AppUtil.ROBOT_DATA_DIR);
    }

    public FlywheelStep(LongSupplier nanoClock, Supplier<File> saveTo) {
        this.nanoClock = nanoClock;
        this.saveTo = saveTo;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        front = hardwareMap.get(DcMotorEx.class, FRONT);
        back = hardwareMap.get(DcMotorEx.class, BACK);
        front.setDirection(DcMotorSimple.Direction.REVERSE);
        back.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx flywheel : List.of(front, back)) {
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        frontGains = front.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        backGains = back.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Start records both flywheels through: " + planned() + ".");
        telemetry.addLine("Load no pollen, and let both wheels come to rest first.");
        telemetry.addData(FRONT + " PIDF", gains(frontGains));
        telemetry.addData(BACK + " PIDF", gains(backGains));
        telemetry.addData("battery volts", battery.getVoltage());
    }

    @Override
    public void start() {
        startedAt = nanoClock.getAsLong();
        voltsAtStart = battery.getVoltage();
        state = State.RECORDING;
    }

    @Override
    public void loop() {
        if (state == State.RECORDING) {
            double seconds = (nanoClock.getAsLong() - startedAt) / 1e9;
            if (plan.at(seconds, bothAtRest) instanceof StepPlan.Running running) {
                record(seconds, running);
            } else {
                finish();
            }
        }
        if (state == State.DONE) {
            for (String line : summary) {
                telemetry.addLine(line);
            }
        }
    }

    @Override
    public void stop() {
        if (state == State.RECORDING) {
            finish();
        }
        front.setPower(0);
        back.setPower(0);
    }

    private void record(double seconds, StepPlan.Running running) {
        double target = running.phase() instanceof StepPlan.Step step ? step.ticksPerSecond() : 0;
        if (responses.isEmpty() || responses.get(responses.size() - 1).index() != running.index()) {
            responses.add(new PhaseResponse(
                    running.index(),
                    running.phase(),
                    seconds - running.secondsIn(),
                    new StepResponse(target),
                    new StepResponse(target)));
        }
        if (running.phase() instanceof StepPlan.Step) {
            front.setVelocity(target);
            back.setVelocity(target);
        } else {
            front.setPower(0);
            back.setPower(0);
        }
        double frontVelocity = front.getVelocity();
        double backVelocity = back.getVelocity();
        double frontAmps = front.getCurrent(CurrentUnit.AMPS);
        double backAmps = back.getCurrent(CurrentUnit.AMPS);
        lastVolts = battery.getVoltage();
        lastSeconds = seconds;
        samples++;
        bothAtRest = frontVelocity == 0 && backVelocity == 0;
        PhaseResponse response = responses.get(responses.size() - 1);
        response.front().add(running.secondsIn(), frontVelocity);
        response.back().add(running.secondsIn(), backVelocity);
        rows.append(String.format(
                        Locale.US,
                        "%.4f,%.1f,%.1f,%.3f,%.3f,%.3f,%.0f",
                        seconds,
                        frontVelocity,
                        backVelocity,
                        frontAmps,
                        backAmps,
                        lastVolts,
                        target))
                .append('\n');
        telemetry.addData("seconds", "%.2f", seconds);
        telemetry.addData("phase", described(running.phase()));
        telemetry.addData(FRONT + " rpm", "%.0f", rpm(frontVelocity));
        telemetry.addData(BACK + " rpm", "%.0f", rpm(backVelocity));
    }

    private void finish() {
        front.setPower(0);
        back.setPower(0);
        state = State.DONE;
        List<String> lines = new ArrayList<>();
        lines.add("plan: " + planned());
        lines.add(FRONT + " RUN_USING_ENCODER PIDF: " + gains(frontGains));
        lines.add(BACK + " RUN_USING_ENCODER PIDF: " + gains(backGains));
        lines.add(String.format(Locale.US, "battery volts at start: %.3f", voltsAtStart));
        lines.add(String.format(Locale.US, "battery volts at end: %.3f", lastVolts));
        lines.add(String.format(Locale.US, "samples: %d over %.2f s", samples, lastSeconds));
        for (PhaseResponse response : responses) {
            lines.add(String.format(
                    Locale.US,
                    "phase %d, %s, from %.2f s:",
                    response.index() + 1,
                    described(response.phase()),
                    response.startedAt()));
            if (response.phase() instanceof StepPlan.Step) {
                lines.addAll(stepped(FRONT, response.front()));
                lines.addAll(stepped(BACK, response.back()));
            } else {
                lines.add(coasted(FRONT, response.front()));
                lines.add(coasted(BACK, response.back()));
            }
        }
        lines.addAll(saved(lines));
        summary = lines;
    }

    private String planned() {
        List<String> phases = new ArrayList<>();
        for (StepPlan.Phase phase : plan.phases()) {
            phases.add(described(phase));
        }
        return String.join(", then ", phases);
    }

    private static String described(StepPlan.Phase phase) {
        if (phase instanceof StepPlan.Step step) {
            return String.format(
                    Locale.US,
                    "step to %.0f ticks/s (%.0f rpm) for %.0f s",
                    step.ticksPerSecond(),
                    rpm(step.ticksPerSecond()),
                    step.seconds());
        }
        if (phase instanceof StepPlan.Coast coast) {
            return String.format(Locale.US, "coast unpowered until at rest, for at most %.0f s", coast.atMostSeconds());
        }
        return phase.toString();
    }

    private static String coasted(String name, StepResponse response) {
        OptionalDouble rested = response.settledWithin(0);
        double from = response.first().map(StepResponse.Sample::value).orElse(0.0);
        return rested.isPresent()
                ? String.format(
                        Locale.US, "%s coasted from %.0f ticks/s to rest at %.2f s", name, from, rested.getAsDouble())
                : String.format(
                        Locale.US,
                        "%s coasted from %.0f ticks/s and was still at %.0f ticks/s at %.2f s",
                        name,
                        from,
                        response.last().map(StepResponse.Sample::value).orElse(0.0),
                        response.last().map(StepResponse.Sample::seconds).orElse(0.0));
    }

    private static List<String> stepped(String name, StepResponse response) {
        List<String> lines = new ArrayList<>();
        response.peak()
                .ifPresent(peak -> lines.add(String.format(
                        Locale.US,
                        "%s peak: %.0f ticks/s (%.0f rpm) at %.2f s",
                        name,
                        peak.value(),
                        rpm(peak.value()),
                        peak.seconds())));
        OptionalDouble settled = response.settledWithin(SETTLED_FRACTION);
        lines.add(
                settled.isPresent()
                        ? String.format(
                                Locale.US,
                                "%s settled within %.0f%% at %.2f s",
                                name,
                                SETTLED_FRACTION * 100,
                                settled.getAsDouble())
                        : String.format(
                                Locale.US,
                                "%s not settled within %.0f%% by %.2f s",
                                name,
                                SETTLED_FRACTION * 100,
                                response.last().map(StepResponse.Sample::seconds).orElse(0.0)));
        return lines;
    }

    private List<String> saved(List<String> lines) {
        File folder = saveTo.get();
        String stem = "flywheel-step-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
        File csv = new File(folder, stem + ".csv");
        File txt = new File(folder, stem + ".txt");
        try {
            if (!folder.isDirectory() && !folder.mkdirs()) {
                throw new IOException("could not make " + folder);
            }
            try (Writer writer = new FileWriter(csv)) {
                writer.write(HEADER + "\n" + rows);
            }
            try (Writer writer = new FileWriter(txt)) {
                writer.write(String.join("\n", lines) + "\n");
            }
            return List.of("saved: " + csv.getPath(), "saved: " + txt.getPath());
        } catch (IOException e) {
            return List.of("could not save the recording: " + e.getMessage());
        }
    }

    private static double rpm(double ticksPerSecond) {
        return ticksPerSecond / TICKS_PER_TURN * 60;
    }

    private static String gains(PIDFCoefficients gains) {
        return "p=" + gains.p + " i=" + gains.i + " d=" + gains.d + " f=" + gains.f + " algorithm=" + gains.algorithm;
    }
}
