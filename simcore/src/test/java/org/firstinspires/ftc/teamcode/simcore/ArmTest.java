package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.Map;
import org.junit.Test;

public class ArmTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final double STANDARD_GRAVITY = 9.80665;

    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    private static Map<ArmValue, Double> values(Object... pairs) {
        Map<ArmValue, Double> values = new EnumMap<>(ArmValue.class);
        for (int i = 0; i < pairs.length; i += 2) {
            values.put((ArmValue) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return values;
    }

    private static Arm arm(RevMotor motor, RaiseDirection direction, Object... pairs) {
        return Valid.value(Arm.of(motor, values(pairs), Valid.value(DeviceName.of("arm")), direction));
    }

    private static Arm arm(Object... pairs) {
        return arm(RevMotor.HD_HEX, RaiseDirection.RAISES, pairs);
    }

    private static Arm.Stepped run(Arm arm, MotorDrive drive, double seconds) {
        Arm.Stepped stepped = new Arm.Stepped(arm.start(), 0, arm.stopAt(arm.start()));
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            stepped = arm.step(stepped.state(), drive, LOOP);
        }
        return stepped;
    }

    @Test
    public void anArmByDefaultIsAHalfKiloAFifthOfAMetreOutOnSixtyToOneBetweenStopsAtMinusThirtyAndNinetyDegrees() {
        Arm arm = arm();

        assertEquals(60, arm.value(ArmValue.GEAR_RATIO), 0);
        assertEquals(0.5, arm.value(ArmValue.MASS), 0);
        assertEquals(0.2, arm.value(ArmValue.PIVOT_TO_MASS), 0);
        assertEquals(-30, arm.value(ArmValue.LOWER_STOP), 0);
        assertEquals(90, arm.value(ArmValue.UPPER_STOP), 0);
        assertEquals(-30, arm.value(ArmValue.START), 0);
        assertEquals(-30, arm.start().degrees(), 1e-12);
        assertEquals(0, arm.start().radiansPerSecond(), 0);
    }

    @Test
    public void eachValueIsNamedWithItsLabelUnitAndRange() {
        assertEquals("gear_ratio", ArmValue.GEAR_RATIO.asked());
        assertEquals("Gear ratio", ArmValue.GEAR_RATIO.label());
        assertEquals(":1", ArmValue.GEAR_RATIO.unit());
        assertEquals(1, ArmValue.GEAR_RATIO.least(), 0);
        assertEquals(1000, ArmValue.GEAR_RATIO.most(), 0);
        assertEquals("kg", ArmValue.MASS.unit());
        assertEquals("m", ArmValue.PIVOT_TO_MASS.unit());
        assertEquals("deg", ArmValue.START.unit());
        assertEquals(ArmValue.UPPER_STOP, Valid.value(ArmValue.named("upper_stop_deg")));
        assertTrue(rejection(ArmValue.named("length")).startsWith("an arm's value is gear_ratio, "));
    }

    @Test
    public void aValueOutsideItsRangeIsRefusedNamingTheRule() {
        assertEquals(
                "Gear ratio is from 1.0 to 1000.0 :1, not 0.5",
                rejection(Arm.of(
                        RevMotor.HD_HEX,
                        values(ArmValue.GEAR_RATIO, 0.5),
                        Valid.value(DeviceName.of("arm")),
                        RaiseDirection.RAISES)));
        assertEquals(
                "Arm mass is from 0.01 to 20.0 kg, not NaN",
                rejection(Arm.of(
                        RevMotor.HD_HEX,
                        values(ArmValue.MASS, Double.NaN),
                        Valid.value(DeviceName.of("arm")),
                        RaiseDirection.RAISES)));
    }

    @Test
    public void anArmsLowerStopIsBelowItsUpperAndItStartsBetweenThem() {
        DeviceName name = Valid.value(DeviceName.of("arm"));

        assertEquals(
                "an arm's lower stop is below its upper stop, not at 90.0 deg with the upper at 45.0 deg",
                rejection(Arm.of(
                        RevMotor.HD_HEX,
                        values(ArmValue.LOWER_STOP, 90, ArmValue.UPPER_STOP, 45, ArmValue.START, 60),
                        name,
                        RaiseDirection.RAISES)));
        assertEquals(
                "an arm starts between its stops, -30.0 to 90.0 deg, not at 100.0 deg",
                rejection(Arm.of(RevMotor.HD_HEX, values(ArmValue.START, 100), name, RaiseDirection.RAISES)));
    }

    @Test
    public void anArmDrivenAtHalfPowerRisesToItsUpperStopAndStallsThereAtHalfItsMotorsStallCurrent() {
        Arm arm = arm();

        Arm.Stepped rising = run(arm, MotorDrive.driven(6), 0.2);
        assertTrue(
                "rising: " + rising,
                rising.state().degrees() > -30 && rising.state().radiansPerSecond() > 0);
        assertEquals(HardStop.NONE, rising.stop());

        Arm.Stepped stalled = run(arm, MotorDrive.driven(6), 3);
        assertEquals(90, stalled.state().degrees(), 1e-9);
        assertEquals(0, stalled.state().radiansPerSecond(), 0);
        assertEquals(HardStop.UPPER, stalled.stop());
        assertEquals(4.25, stalled.amps(), 1e-9);
    }

    @Test
    public void anArmLeftToCoastBelowItsUpperStopFallsToItsLowerStopUnderGravity() {
        Arm arm = arm(ArmValue.START, 60);

        Arm.Stepped fallen = run(arm, MotorDrive.coasting(), 3);

        assertEquals(-30, fallen.state().degrees(), 1e-9);
        assertEquals(HardStop.LOWER, fallen.stop());
        assertEquals(0, fallen.amps(), 0);
    }

    @Test
    public void aCoastingArmFallsAsAPendulumWouldAtFirst() {
        Arm arm = arm(ArmValue.START, 0, ArmValue.PIVOT_TO_MASS, 0.5);

        Arm.Stepped first = arm.step(arm.start(), MotorDrive.coasting(), LOOP);

        double accelerating = -STANDARD_GRAVITY / 0.5;
        assertEquals(accelerating * 0.02, first.state().radiansPerSecond(), 1e-4);
    }

    @Test
    public void anArmWhoseMotorBrakesStillFallsToItsLowerStopButSlowerThanOneThatCoasts() {
        Arm arm = arm(ArmValue.START, 60);

        double braking = run(arm, MotorDrive.driven(0), 0.1).state().degrees();
        double coasting = run(arm, MotorDrive.coasting(), 0.1).state().degrees();

        assertTrue(braking + " braked against " + coasting + " coasting", braking < 60 && braking > coasting);
        assertEquals(-30, run(arm, MotorDrive.driven(0), 30).state().degrees(), 1e-9);
    }

    @Test
    public void aLightArmOnTwelveVoltsTurnsAtItsMotorsFreeSpeedThroughTheGears() {
        Arm arm = arm(
                ArmValue.MASS, 0.01,
                ArmValue.PIVOT_TO_MASS, 0.01,
                ArmValue.LOWER_STOP, -180,
                ArmValue.UPPER_STOP, 180,
                ArmValue.START, -180);

        Arm.Stepped turning = run(arm, MotorDrive.driven(12), 0.2);

        assertEquals(
                RevMotor.HD_HEX.freeRadiansPerSecond() / 60, turning.state().radiansPerSecond(), 1e-2);
    }

    @Test
    public void anArmSetToLowerOnPositivePowerFallsWhenDrivenForward() {
        Arm arm = arm(RevMotor.CORE_HEX, RaiseDirection.LOWERS, ArmValue.START, 60, ArmValue.GEAR_RATIO, 1);

        Arm.Stepped lowered = run(arm, MotorDrive.driven(12), 3);

        assertEquals(HardStop.LOWER, lowered.stop());
        assertEquals(4.4, lowered.amps(), 1e-9);
    }

    private static Arm fitted(Arm arm, double kS, double kV, double kA) {
        Map<FittedValue, Double> fit = new EnumMap<>(FittedValue.class);
        fit.put(FittedValue.KS, kS);
        fit.put(FittedValue.KV, kV);
        fit.put(FittedValue.KA, kA);
        return Valid.value(RunsOn.fitted(fit).map(arm::runningOn));
    }

    @Test
    public void onFittedValuesACoastingArmStillFallsAsAPendulumOfItsReachWouldWhateverItsMass() {
        Arm light = fitted(arm(ArmValue.START, 0, ArmValue.PIVOT_TO_MASS, 0.5), 0, 0.004, 0.0001);
        Arm heavy = fitted(arm(ArmValue.START, 0, ArmValue.PIVOT_TO_MASS, 0.5, ArmValue.MASS, 5), 0, 0.004, 0.0001);

        double accelerating = -STANDARD_GRAVITY / 0.5;
        assertEquals(
                accelerating * 0.02,
                light.step(light.start(), MotorDrive.coasting(), LOOP).state().radiansPerSecond(),
                1e-4);
        assertEquals(
                accelerating * 0.02,
                heavy.step(heavy.start(), MotorDrive.coasting(), LOOP).state().radiansPerSecond(),
                1e-4);
    }

    @Test
    public void onFittedValuesAnArmFallsToItsLowerStopAndIsDrivenUpToStallAtItsUpperOne() {
        Arm arm = fitted(arm(ArmValue.START, 60), 0.5, 0.004, 0.0001);

        Arm.Stepped fallen = run(arm, MotorDrive.coasting(), 3);
        Arm.Stepped stalled = run(arm, MotorDrive.driven(12), 3);

        assertEquals(-30, fallen.state().degrees(), 1e-9);
        assertEquals(HardStop.LOWER, fallen.stop());
        assertEquals(90, stalled.state().degrees(), 1e-9);
        assertEquals(0, stalled.state().radiansPerSecond(), 0);
        assertEquals(HardStop.UPPER, stalled.stop());
        assertEquals(8.5, stalled.amps(), 1e-9);
    }

    @Test
    public void itsMotorsEncoderCountsTheMotorShaftFromWhereTheArmStarted() {
        Arm arm = arm(ArmValue.START, 0);

        Arm.Stepped stalled = run(arm, MotorDrive.driven(12), 3);

        assertEquals(60 * 28 / 4.0, arm.count(stalled.state()).ticks(), 1e-6);
        assertEquals(0, arm.count(stalled.state()).ticksPerSecond(), 0);
        assertEquals(0, arm.count(arm.start()).ticks(), 0);
    }

    @Test
    public void anArmSetToLowerOnPositivePowerCountsDownAsItRises() {
        Arm arm = arm(RevMotor.CORE_HEX, RaiseDirection.LOWERS, ArmValue.START, 0, ArmValue.GEAR_RATIO, 2);

        Arm.Stepped raised = run(arm, MotorDrive.driven(-12), 3);

        assertEquals(HardStop.UPPER, raised.stop());
        assertEquals(-2 * 288 / 4.0, arm.count(raised.state()).ticks(), 1e-6);
    }
}
