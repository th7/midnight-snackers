package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.google.gson.JsonElement;
import com.google.gson.JsonNull;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.firstinspires.ftc.teamcode.sim.SimDriverStation.State;
import org.firstinspires.ftc.teamcode.simcore.Flywheels;
import org.firstinspires.ftc.teamcode.simcore.Handover;
import org.firstinspires.ftc.teamcode.simcore.Intake;
import org.firstinspires.ftc.teamcode.simcore.Launch;
import org.firstinspires.ftc.teamcode.simcore.RigWorld;
import org.firstinspires.ftc.teamcode.simcore.RobotDescription;
import org.firstinspires.ftc.teamcode.simcore.Spinner;

public final class SimRecording implements SimReplayPage.Source {
    public sealed interface Chamber {
        record Empty() implements Chamber {}

        record Holds(Launch.Why why) implements Chamber {}
    }

    public record Mechanisms(
            int held,
            Intake.Way intake,
            Spinner.Turning spinner,
            double spinnerTurns,
            double rampDegrees,
            boolean rampUp,
            int fed,
            Handover.Why handing,
            Flywheels.Turning front,
            Flywheels.Turning back,
            int launched,
            Chamber chamber) {
        public static final Mechanisms NONE = new Mechanisms(
                0,
                Intake.Way.STILL,
                Spinner.Turning.still(),
                0,
                0,
                false,
                0,
                Handover.Why.SPINNER_NOT_CLOCKWISE,
                Flywheels.Turning.still(),
                Flywheels.Turning.still(),
                0,
                new Chamber.Empty());

        public double mismatch() {
            return Flywheels.mismatch(front, back);
        }
    }

    public sealed interface Where {
        record OnTheField() implements Where {}

        record OnARig(List<RigWorld.Reading> arms, List<String> idled) implements Where {}
    }

    public static final class Tick {
        public final double seconds;
        public final Pose2d truePose;

        public final String step;

        public final double[] wheelPowers;

        public final List<TelemetryPacket> packets;

        public final State gamepad1;

        public final State gamepad2;

        public final double[][] pieces;

        public final Map<String, Integer> scored;

        public final Map<String, Double> tilt;

        public final Mechanisms mechanisms;

        public final Where where;

        private Tick(Builder building) {
            this.seconds = building.seconds;
            this.truePose = building.truePose;
            this.step = building.step;
            this.wheelPowers = building.wheelPowers;
            this.packets = building.packets;
            this.gamepad1 = building.gamepad1;
            this.gamepad2 = building.gamepad2;
            this.pieces = building.pieces;
            this.scored = building.scored;
            this.tilt = building.tilt;
            this.mechanisms = building.mechanisms;
            this.where = building.where;
        }

        public static Builder at(
                double seconds, Pose2d truePose, String step, double[] wheelPowers, List<TelemetryPacket> packets) {
            return new Builder(seconds, truePose, step, wheelPowers, packets);
        }

        public static final class Builder {
            private final double seconds;
            private final Pose2d truePose;
            private final String step;
            private final double[] wheelPowers;
            private final List<TelemetryPacket> packets;
            private State gamepad1;
            private State gamepad2;
            private double[][] pieces;
            private Map<String, Integer> scored = Map.of();
            private Map<String, Double> tilt = Map.of();
            private Mechanisms mechanisms = Mechanisms.NONE;
            private Where where = new Where.OnTheField();

            private Builder(
                    double seconds, Pose2d truePose, String step, double[] wheelPowers, List<TelemetryPacket> packets) {
                this.seconds = seconds;
                this.truePose = truePose;
                this.step = step;
                this.wheelPowers = wheelPowers;
                this.packets = packets;
            }

            public Builder drivenBy(State gamepad1, State gamepad2) {
                this.gamepad1 = gamepad1;
                this.gamepad2 = gamepad2;
                return this;
            }

            public Builder withBalls(double[][] pieces) {
                this.pieces = pieces;
                return this;
            }

            public Builder scoring(Map<String, Integer> scored) {
                this.scored = scored;
                return this;
            }

            public Builder tilted(Map<String, Double> tilt) {
                this.tilt = tilt;
                return this;
            }

            public Builder turning(Mechanisms mechanisms) {
                this.mechanisms = mechanisms;
                return this;
            }

            public Builder onARig(List<RigWorld.Reading> arms, List<String> idled) {
                this.where = new Where.OnARig(List.copyOf(arms), List.copyOf(idled));
                return this;
            }

            public Tick tick() {
                return new Tick(this);
            }
        }
    }

    private final String name;
    private final String kind;
    private final List<Tick> ticks = new ArrayList<>();
    private String outcome = null;
    private String madeOn = SimDescription.described(RobotDescription.reginalds());
    private Optional<SimDriverStation.Placement.OnARig> rig = Optional.empty();

    public SimRecording(String name) {
        this(name, SimCatalog.AUTO);
    }

    public SimRecording(String name, String kind) {
        this.name = name;
        this.kind = kind;
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public String kind() {
        return kind;
    }

    /** A recording knows the run it is and nothing of whether it was played as a match. */
    @Override
    public JsonElement match() {
        return JsonNull.INSTANCE;
    }

    public synchronized void madeOn(String described) {
        madeOn = described;
    }

    @Override
    public synchronized String madeOn() {
        return madeOn;
    }

    public synchronized void onARig(SimDriverStation.Placement.OnARig placed) {
        rig = Optional.of(placed);
    }

    @Override
    public synchronized Optional<SimDriverStation.Placement.OnARig> rig() {
        return rig;
    }

    @Override
    public String ticksJson(int from) {
        StringBuilder array = new StringBuilder("[");
        for (Tick tick : ticksFrom(from)) {
            if (array.length() > 1) {
                array.append(',');
            }
            array.append(SimRunStream.tick(tick));
        }
        return array.append(']').toString();
    }

    public synchronized void add(Tick tick) {
        ticks.add(tick);
    }

    public synchronized List<Tick> ticks() {
        return Collections.unmodifiableList(new ArrayList<>(ticks));
    }

    public synchronized List<Tick> ticksFrom(int from) {
        return Collections.unmodifiableList(new ArrayList<>(ticks.subList(Math.min(from, ticks.size()), ticks.size())));
    }

    public List<Pose2d> poses() {
        List<Tick> snapshot = ticks();
        List<Pose2d> poses = new ArrayList<>(snapshot.size());
        for (Tick tick : snapshot) {
            poses.add(tick.truePose);
        }
        return poses;
    }

    public synchronized void finish(String outcome) {
        if (this.outcome == null) {
            this.outcome = outcome;
        }
    }

    public synchronized boolean finished() {
        return outcome != null;
    }

    @Override
    public synchronized String outcome() {
        return outcome;
    }
}
