package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class RollerTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Map<RollerValue, Double> values(Object... pairs) {
        Map<RollerValue, Double> values = new EnumMap<>(RollerValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((RollerValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return values;
    }

    private static Roller roller(TurnDirection direction, Object... pairs) {
        return Valid.value(Roller.of(RevMotor.HD_HEX, values(pairs), Valid.value(DeviceName.of("roller")), direction));
    }

    private static Roller.Stepped run(Roller roller, MotorDrive drive, double seconds) {
        Roller.Stepped stepped = new Roller.Stepped(roller.start(), 0);
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            stepped = roller.step(stepped.state(), drive, LOOP);
        }
        return stepped;
    }

    @Test
    public void aRollerByDefaultIsAHalfKiloDiscTenCentimetresAcrossAtFiveToOneStartingStill() {
        Roller roller = roller(TurnDirection.COUNTERCLOCKWISE);

        assertEquals(5, roller.value(RollerValue.GEAR_RATIO), 0);
        assertEquals(0.5, roller.value(RollerValue.MASS), 0);
        assertEquals(0.05, roller.value(RollerValue.RADIUS), 0);
        assertEquals(0, roller.start().degrees(), 0);
        assertEquals(0, roller.start().rpm(), 0);
    }

    @Test
    public void eachValueIsNamedWithItsLabelUnitAndRange() {
        assertEquals("radius_m", RollerValue.RADIUS.asked());
        assertEquals("Radius", RollerValue.RADIUS.label());
        assertEquals("m", RollerValue.RADIUS.unit());
        assertEquals("mass_kg", RollerValue.MASS.asked());
        assertEquals(
                "Radius is from 0.005 to 0.5 m, not 0.0",
                rejection(Roller.of(
                        RevMotor.HD_HEX,
                        values(RollerValue.RADIUS, 0),
                        Valid.value(DeviceName.of("roller")),
                        TurnDirection.COUNTERCLOCKWISE)));
    }

    @Test
    public void fullPowerSpinsItUpToItsMotorsFreeSpeedThroughTheGearAsItsCurrentFalls() {
        Roller roller = roller(TurnDirection.COUNTERCLOCKWISE);
        MotorDrive full = MotorDrive.driven(12);

        Roller.Stepped first = run(roller, full, 0.02);
        Roller.Stepped later = run(roller, full, 0.1);
        Roller.Stepped settled = run(roller, full, 1.5);

        assertEquals(150.17, first.state().rpm(), 0.01);
        assertEquals(7.436, first.amps(), 0.001);
        assertEquals(585.0, later.state().rpm(), 0.01);
        assertEquals(4.356, later.amps(), 0.001);
        assertEquals(1199.95, settled.state().rpm(), 0.01);
        assertTrue("its current fell to " + settled.amps(), settled.amps() < 0.001);
    }

    @Test
    public void aClockwiseRollerTurnsTheOtherWayOnPositivePower() {
        Roller.Stepped settled = run(roller(TurnDirection.CLOCKWISE), MotorDrive.driven(12), 1.5);

        assertEquals(-1199.95, settled.state().rpm(), 0.01);
        assertTrue("its current fell to " + settled.amps(), settled.amps() < 0.001);
    }

    @Test
    public void itsAngleIsWhereItsMarkerStandsWithinOneTurn() {
        Roller roller = roller(TurnDirection.COUNTERCLOCKWISE);
        Roller.Stepped settled = run(roller, MotorDrive.driven(12), 1.5);

        assertTrue(settled.state().degrees() >= -180 && settled.state().degrees() < 180);
    }

    @Test
    public void itsMotorCountsTheMotorShaftTurnedThroughTheGear() {
        Roller roller = roller(TurnDirection.COUNTERCLOCKWISE);

        Count count = roller.count(new Roller.State(2 * Math.PI, 2 * Math.PI));

        assertEquals(140, count.ticks(), 1e-9);
        assertEquals(140, count.ticksPerSecond(), 1e-9);
        assertEquals(
                -140,
                roller(TurnDirection.CLOCKWISE)
                        .count(new Roller.State(2 * Math.PI, 0))
                        .ticks(),
                1e-9);
    }

    @Test
    public void aDirectionIsNamedCounterclockwiseOrClockwise() {
        assertEquals(TurnDirection.CLOCKWISE, Valid.value(TurnDirection.named("clockwise")));
        assertEquals("a direction is counterclockwise or clockwise, not 'up'", rejection(TurnDirection.named("up")));
    }
}
