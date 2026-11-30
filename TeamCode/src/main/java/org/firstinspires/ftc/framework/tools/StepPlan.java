package org.firstinspires.ftc.framework.tools;

import java.util.List;

public final class StepPlan {
    public interface Phase {}

    public record Step(double ticksPerSecond, double seconds) implements Phase {}

    public record Coast(double atMostSeconds) implements Phase {}

    public interface Now {}

    public record Running(int index, Phase phase, double secondsIn) implements Now {}

    public record Finished() implements Now {}

    private final List<Phase> phases;
    private int index;
    private double startedAt;

    public StepPlan(List<Phase> phases) {
        this.phases = List.copyOf(phases);
    }

    public List<Phase> phases() {
        return phases;
    }

    public Now at(double seconds, boolean bothAtRest) {
        while (index < phases.size() && over(phases.get(index), seconds - startedAt, bothAtRest)) {
            startedAt = seconds;
            index++;
        }
        return index < phases.size()
                ? new Running(index, phases.get(index), seconds - startedAt)
                : new Finished();
    }

    private static boolean over(Phase phase, double secondsIn, boolean bothAtRest) {
        if (phase instanceof Coast coast) {
            return bothAtRest || secondsIn > coast.atMostSeconds();
        }
        return phase instanceof Step step && secondsIn > step.seconds();
    }
}
