package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class RunsOnTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Map<FittedValue, Double> values(Object... pairs) {
        Map<FittedValue, Double> values = new EnumMap<>(FittedValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((FittedValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return values;
    }

    @Test
    public void aMechanismRunsOnItsPhysicalValuesOrOnFittedOnes() {
        assertEquals("physical", RunsOn.physical().asked());
        assertEquals("fitted", Valid.value(RunsOn.fitted(values())).asked());
        assertEquals(RunsOn.physical(), Valid.value(RunsOn.named("physical", values())));
        assertEquals(
                "a mechanism runs on physical or fitted values, not 'guessed'",
                rejection(RunsOn.named("guessed", values())));
    }

    @Test
    public void fittedValuesAreKsKvAndKaAtTheMotorsEncoderEachWithItsLabelUnitAndRange() {
        assertEquals("ks_volts", FittedValue.KS.asked());
        assertEquals("kS", FittedValue.KS.label());
        assertEquals("V", FittedValue.KS.unit());
        assertEquals("kv_volt_seconds_per_tick", FittedValue.KV.asked());
        assertEquals("kV", FittedValue.KV.label());
        assertEquals("V s/tick", FittedValue.KV.unit());
        assertEquals(0.0004, FittedValue.KV.least(), 0);
        assertEquals(0.2, FittedValue.KV.most(), 0);
        assertEquals("ka_volt_seconds_squared_per_tick", FittedValue.KA.asked());
        assertEquals("kA", FittedValue.KA.label());
        assertEquals("V s^2/tick", FittedValue.KA.unit());
    }

    @Test
    public void fittedValuesNotGivenAreReginaldsFrontFlywheelsAsBuilt() {
        RunsOn.Fitted fitted = (RunsOn.Fitted) Valid.value(RunsOn.fitted(values()));

        assertEquals(2.69, fitted.value(FittedValue.KS), 0);
        assertEquals(0.004084, fitted.value(FittedValue.KV), 0);
        assertEquals(0.00386, fitted.value(FittedValue.KA), 0);
        assertEquals(
                RobotDescription.reginalds()
                        .flywheels()
                        .map(wheels -> wheels.motor(Flywheels.Side.FRONT).toString())
                        .orElse("none"),
                fitted.feedforward().toString());
    }

    @Test
    public void aKvOutsideItsRangeIsRefusedNamingTheRule() {
        assertEquals("kV is from 4.0E-4 to 0.2 V s/tick, not 1.0", rejection(RunsOn.fitted(values(FittedValue.KV, 1))));
        assertEquals("kV is from 4.0E-4 to 0.2 V s/tick, not 0.0", rejection(RunsOn.fitted(values(FittedValue.KV, 0))));
        assertTrue(RunsOn.fitted(values(FittedValue.KV, 0.02)) instanceof Checked.Ok);
    }

    @Test
    public void aKsOrKaOutsideItsRangeIsRefusedNamingTheRule() {
        assertEquals("kS is from 0.0 to 12.0 V, not -1.0", rejection(RunsOn.fitted(values(FittedValue.KS, -1))));
        assertEquals(
                "kA is from 1.0E-5 to 1.0 V s^2/tick, not 0.0", rejection(RunsOn.fitted(values(FittedValue.KA, 0))));
    }
}
