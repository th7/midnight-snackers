package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;

import java.util.List;
import org.firstinspires.ftc.framework.tools.StepPlan;
import org.junit.Test;

public class StepPlanTest {
    private static final StepPlan.Step TO_1200 = new StepPlan.Step(1200, 10);
    private static final StepPlan.Coast COAST = new StepPlan.Coast(5);
    private static final StepPlan.Step TO_1800 = new StepPlan.Step(1800, 10);

    private static StepPlan plan() {
        return new StepPlan(List.of(TO_1200, COAST, TO_1800));
    }

    @Test
    public void aStepRunsForItsSecondsWhetherOrNotTheWheelsRest() {
        StepPlan plan = plan();

        assertEquals(new StepPlan.Running(0, TO_1200, 0), plan.at(0, true));
        assertEquals(new StepPlan.Running(0, TO_1200, 10), plan.at(10, true));
        assertEquals(new StepPlan.Running(1, COAST, 0), plan.at(10.5, false));
    }

    @Test
    public void aCoastEndsAtTheFirstMomentBothWheelsRest() {
        StepPlan plan = plan();
        plan.at(10.5, false);

        assertEquals(new StepPlan.Running(1, COAST, 1.5), plan.at(12, false));
        assertEquals(new StepPlan.Running(2, TO_1800, 0), plan.at(13, true));
        assertEquals(new StepPlan.Running(2, TO_1800, 5), plan.at(18, true));
    }

    @Test
    public void aCoastWhoseWheelsNeverRestEndsAtItsLimit() {
        StepPlan plan = plan();
        plan.at(10.5, false);

        assertEquals(new StepPlan.Running(1, COAST, 5), plan.at(15.5, false));
        assertEquals(new StepPlan.Running(2, TO_1800, 0), plan.at(16, false));
    }

    @Test
    public void thePlanIsFinishedOnceItsLastPhaseIsOver() {
        StepPlan plan = plan();
        plan.at(10.5, false);
        plan.at(13, true);

        assertEquals(new StepPlan.Finished(), plan.at(23.5, true));
        assertEquals(new StepPlan.Finished(), plan.at(30, true));
    }

    @Test
    public void aPlanOfNoPhasesIsFinishedFromTheStart() {
        assertEquals(new StepPlan.Finished(), new StepPlan(List.of()).at(0, true));
    }
}
