package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class RigConditionsTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Map<RigCondition, Double> with(RigCondition condition, double value) {
        Map<RigCondition, Double> values = new EnumMap<>(RigCondition.class);
        values.put(condition, value);
        return values;
    }

    private static final DeviceName CONTROL_HUB = Valid.value(DeviceName.of("Control Hub"));

    @Test
    public void aRigsConditionsAsBuiltAreAFlatToFreshBatteryOfATenthOfAnOhmAndATwentyMillisecondLoop() {
        RigConditions built = RigConditions.defaults();

        assertEquals(12.0, built.value(RigCondition.FLATTEST_VOLTS), 0);
        assertEquals(13.8, built.value(RigCondition.FRESHEST_VOLTS), 0);
        assertEquals(0.1, built.value(RigCondition.RESISTANCE_OHMS), 0);
        assertEquals(0.004, built.value(RigCondition.DRAIN_VOLTS_PER_SECOND), 0);
        assertEquals(0.02, built.value(RigCondition.LOOP_SECONDS), 0);
        assertEquals(0.15, built.value(RigCondition.LOOP_SPREAD), 0);
        assertEquals(0.015, built.value(RigCondition.SHORTEST_LOOP_SECONDS), 0);
        assertEquals(0.02, built.value(RigCondition.HICCUP_CHANCE), 0);
        assertEquals(0.08, built.value(RigCondition.SHORTEST_HICCUP_SECONDS), 0);
        assertEquals(0.2, built.value(RigCondition.LONGEST_HICCUP_SECONDS), 0);
        assertEquals(0.1, built.value(RigCondition.SPREAD), 0);
        assertEquals(CONTROL_HUB, built.voltageSensor());
        assertTrue(built.asBuilt());
    }

    @Test
    public void aConditionOutsideItsRangeIsRefusedNamingIt() {
        assertEquals(
                "Battery resistance is from 0.0 to 1.0 ohm, not 2.0",
                rejection(RigConditions.of(with(RigCondition.RESISTANCE_OHMS, 2), CONTROL_HUB)));
    }

    @Test
    public void aFreshestBatteryBelowTheFlattestIsRefusedNamingTheRule() {
        Map<RigCondition, Double> values = with(RigCondition.FLATTEST_VOLTS, 13);
        values.put(RigCondition.FRESHEST_VOLTS, 12.5);

        assertEquals(
                "Flattest battery may not be more than freshest battery, not 13.0 V against 12.5 V",
                rejection(RigConditions.of(values, CONTROL_HUB)));
    }

    @Test
    public void eachPairIsTheRightWayRound() {
        Map<RigCondition, Double> hiccups = with(RigCondition.SHORTEST_HICCUP_SECONDS, 0.3);
        Map<RigCondition, Double> loops = with(RigCondition.SHORTEST_LOOP_SECONDS, 0.03);
        Map<RigCondition, Double> longLoop = with(RigCondition.LOOP_SECONDS, 0.1);

        assertEquals(
                "Shortest hiccup may not be more than longest hiccup, not 0.3 s against 0.2 s",
                rejection(RigConditions.of(hiccups, CONTROL_HUB)));
        assertEquals(
                "Shortest loop may not be more than loop period, not 0.03 s against 0.02 s",
                rejection(RigConditions.of(loops, CONTROL_HUB)));
        assertEquals(
                "Loop period may not be more than shortest hiccup, not 0.1 s against 0.08 s",
                rejection(RigConditions.of(longLoop, CONTROL_HUB)));
    }

    @Test
    public void conditionsWithAnyValueOrTheSensorChangedAreNotAsBuilt() {
        RigConditions sagging = Valid.value(RigConditions.of(with(RigCondition.RESISTANCE_OHMS, 0.2), CONTROL_HUB));
        RigConditions renamed =
                Valid.value(RigConditions.of(new EnumMap<>(RigCondition.class), Valid.value(DeviceName.of("battery"))));

        assertEquals(0.2, sagging.value(RigCondition.RESISTANCE_OHMS), 0);
        assertTrue(!sagging.asBuilt());
        assertTrue(!renamed.asBuilt());
        assertEquals(
                RigConditions.defaults(),
                Valid.value(RigConditions.of(new EnumMap<>(RigCondition.class), CONTROL_HUB)));
    }
}
