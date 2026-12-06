package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class LiftTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final double STANDARD_GRAVITY = 9.80665;

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Map<LiftValue, Double> values(Object... pairs) {
        Map<LiftValue, Double> values = new EnumMap<>(LiftValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((LiftValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return values;
    }

    private static Lift lift(RevMotor motor, RaiseDirection direction, Object... pairs) {
        return Valid.value(Lift.of(motor, values(pairs), Valid.value(DeviceName.of("lift")), direction));
    }

    private static Lift lift(Object... pairs) {
        return lift(RevMotor.HD_HEX, RaiseDirection.RAISES, pairs);
    }

    private static Lift.Stepped run(Lift lift, MotorDrive drive, double seconds) {
        Lift.Stepped stepped = new Lift.Stepped(lift.start(), 0, lift.stopAt(lift.start()));
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            stepped = lift.step(stepped.state(), drive, LOOP);
        }
        return stepped;
    }

    @Test
    public void aLiftByDefaultIsAKiloCarriageOnAFourCentimetreSpoolAtTwentyToOneWithSixtyCentimetresOfTravel() {
        Lift lift = lift();

        assertEquals(20, lift.value(LiftValue.GEAR_RATIO), 0);
        assertEquals(0.04, lift.value(LiftValue.SPOOL_DIAMETER), 0);
        assertEquals(1, lift.value(LiftValue.MASS), 0);
        assertEquals(0, lift.value(LiftValue.LOWER_STOP), 0);
        assertEquals(0.6, lift.value(LiftValue.UPPER_STOP), 0);
        assertEquals(0, lift.value(LiftValue.START), 0);
        assertEquals(0, lift.start().metres(), 0);
        assertEquals(0, lift.start().metresPerSecond(), 0);
        assertEquals(HardStop.LOWER, lift.stopAt(lift.start()));
    }

    @Test
    public void eachValueIsNamedWithItsLabelUnitAndRange() {
        assertEquals("spool_diameter_m", LiftValue.SPOOL_DIAMETER.asked());
        assertEquals("Spool diameter", LiftValue.SPOOL_DIAMETER.label());
        assertEquals("m", LiftValue.SPOOL_DIAMETER.unit());
        assertEquals("Carriage mass", LiftValue.MASS.label());
        assertEquals("kg", LiftValue.MASS.unit());
        assertEquals("start_m", LiftValue.START.asked());
        assertEquals(0, LiftValue.LOWER_STOP.least(), 0);
        assertEquals(3, LiftValue.UPPER_STOP.most(), 0);
        assertEquals(
                "Spool diameter is from 0.005 to 0.5 m, not 0.0",
                rejection(Lift.of(
                        RevMotor.HD_HEX,
                        values(LiftValue.SPOOL_DIAMETER, 0),
                        Valid.value(DeviceName.of("lift")),
                        RaiseDirection.RAISES)));
    }

    @Test
    public void aLiftsLowerStopIsBelowItsUpperAndItStartsBetweenThem() {
        DeviceName name = Valid.value(DeviceName.of("lift"));

        assertEquals(
                "a lift's lower stop is below its upper stop, not at 0.6 m with the upper at 0.6 m",
                rejection(Lift.of(RevMotor.HD_HEX, values(LiftValue.LOWER_STOP, 0.6), name, RaiseDirection.RAISES)));
        assertEquals(
                "a lift starts between its stops, 0.0 to 0.6 m, not at 1.0 m",
                rejection(Lift.of(RevMotor.HD_HEX, values(LiftValue.START, 1), name, RaiseDirection.RAISES)));
    }

    @Test
    public void aLiftDrivenAtHalfPowerRisesToItsUpperStopAndStallsThereAtHalfItsMotorsStallCurrent() {
        Lift lift = lift();

        Lift.Stepped rising = run(lift, MotorDrive.driven(6), 0.2);
        assertTrue(
                "rising: " + rising,
                rising.state().metres() > 0 && rising.state().metresPerSecond() > 0);
        assertEquals(HardStop.NONE, rising.stop());

        Lift.Stepped stalled = run(lift, MotorDrive.driven(6), 3);
        assertEquals(0.6, stalled.state().metres(), 1e-12);
        assertEquals(0, stalled.state().metresPerSecond(), 0);
        assertEquals(HardStop.UPPER, stalled.stop());
        assertEquals(4.25, stalled.amps(), 1e-9);
    }

    @Test
    public void aCoastingCarriageFallsFreelyAtFirstAndStopsDeadOnItsLowerStop() {
        Lift lift = lift(LiftValue.START, 0.3);

        Lift.Stepped first = lift.step(lift.start(), MotorDrive.coasting(), LOOP);
        assertEquals(-STANDARD_GRAVITY * 0.02, first.state().metresPerSecond(), 1e-9);

        Lift.Stepped fallen = run(lift, MotorDrive.coasting(), 1);
        assertEquals(0, fallen.state().metres(), 0);
        assertEquals(0, fallen.state().metresPerSecond(), 0);
        assertEquals(HardStop.LOWER, fallen.stop());
        assertEquals(0, fallen.amps(), 0);
    }

    @Test
    public void onFittedValuesACoastingCarriageStillFallsFreelyAndStopsDeadOnItsLowerStop() {
        Map<FittedValue, Double> fit = new EnumMap<>(FittedValue.class);
        fit.put(FittedValue.KS, 0.0);
        fit.put(FittedValue.KV, 0.004);
        fit.put(FittedValue.KA, 0.0001);
        Lift lift = lift(LiftValue.START, 0.3).runningOn(Valid.value(RunsOn.fitted(fit)));

        Lift.Stepped first = lift.step(lift.start(), MotorDrive.coasting(), LOOP);
        assertEquals(-STANDARD_GRAVITY * 0.02, first.state().metresPerSecond(), 1e-9);

        Lift.Stepped fallen = run(lift, MotorDrive.coasting(), 1);
        assertEquals(0, fallen.state().metres(), 0);
        assertEquals(0, fallen.state().metresPerSecond(), 0);
        assertEquals(HardStop.LOWER, fallen.stop());
        assertEquals("fitted", lift.runsOn().asked());
    }

    @Test
    public void aCarriageWhoseMotorBrakesStillFallsToItsLowerStopButSlowerThanOneThatCoasts() {
        Lift lift = lift(LiftValue.START, 0.3);

        double braking = run(lift, MotorDrive.driven(0), 0.1).state().metres();
        double coasting = run(lift, MotorDrive.coasting(), 0.1).state().metres();

        assertTrue(braking + " braked against " + coasting + " coasting", braking < 0.3 && braking > coasting);
        assertEquals(HardStop.LOWER, run(lift, MotorDrive.driven(0), 30).stop());
    }

    @Test
    public void aLightCarriageOnTwelveVoltsRisesAtItsMotorsFreeSpeedThroughTheGearsOnTheSpool() {
        Lift lift = lift(LiftValue.MASS, 0.01, LiftValue.UPPER_STOP, 3);

        Lift.Stepped rising = run(lift, MotorDrive.driven(12), 0.2);

        assertEquals(6000 * 2 * Math.PI / 60 / 20 * 0.02, rising.state().metresPerSecond(), 1e-3);
    }

    @Test
    public void aLiftSetToLowerOnPositivePowerIsDrivenDownByIt() {
        Lift lift = lift(RevMotor.CORE_HEX, RaiseDirection.LOWERS, LiftValue.START, 0.3, LiftValue.GEAR_RATIO, 1);

        Lift.Stepped lowered = run(lift, MotorDrive.driven(12), 3);

        assertEquals(HardStop.LOWER, lowered.stop());
        assertEquals(4.4, lowered.amps(), 1e-9);
    }

    @Test
    public void itsMotorsEncoderCountsTheMotorShaftFromWhereTheCarriageStarted() {
        Lift lift = lift();

        Lift.Stepped stalled = run(lift, MotorDrive.driven(12), 3);

        assertEquals(
                0.6 / (Math.PI * 0.04) * 20 * 28, lift.count(stalled.state()).ticks(), 1e-6);
        assertEquals(0, lift.count(stalled.state()).ticksPerSecond(), 0);
        assertEquals(0, lift.count(lift.start()).ticks(), 0);
    }

    @Test
    public void aLiftSetToLowerOnPositivePowerCountsDownAsItRises() {
        Lift lift = lift(RevMotor.CORE_HEX, RaiseDirection.LOWERS, LiftValue.GEAR_RATIO, 2);

        Lift.Stepped raised = run(lift, MotorDrive.driven(-12), 8);

        assertEquals(HardStop.UPPER, raised.stop());
        assertEquals(
                -0.6 / (Math.PI * 0.04) * 2 * 288, lift.count(raised.state()).ticks(), 1e-6);
    }
}
