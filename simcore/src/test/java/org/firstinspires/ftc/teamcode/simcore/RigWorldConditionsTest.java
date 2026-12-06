package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.Test;

public class RigWorldConditionsTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final DeviceName ARM = Valid.value(DeviceName.of("arm"));
    private static final DeviceName ROLLER = Valid.value(DeviceName.of("roller"));

    private static RigConditions conditions(Object... changed) {
        Map<RigCondition, Double> values = new EnumMap<>(RigCondition.class);
        for (int i = 0; i < changed.length; i += 2) {
            values.put((RigCondition) changed[i], ((Number) changed[i + 1]).doubleValue());
        }
        return Valid.value(RigConditions.of(values, DeviceName.controlHub()));
    }

    private static Rig anArmAndARoller(RigConditions conditions) {
        Arm arm = Valid.value(Arm.of(RevMotor.HD_HEX, Map.of(), ARM, RaiseDirection.RAISES));
        Roller roller = Valid.value(Roller.of(RevMotor.HD_HEX, Map.of(), ROLLER, TurnDirection.COUNTERCLOCKWISE));
        return Valid.value(Rig.of(
                List.of(
                        new Rig.ArmMechanism(Valid.value(MechanismName.of("arm")), arm),
                        new Rig.RollerMechanism(Valid.value(MechanismName.of("roller")), roller)),
                conditions));
    }

    private static RigWorld.Asked powered(MotorType type, double power) {
        return new RigWorld.Asked(
                new HubPort.Wrote(
                        type,
                        Sense.FORWARD,
                        RunMode.RUN_WITHOUT_ENCODER,
                        new Written.Powered(power),
                        new HubPort.Target(0, TargetTolerance.sdkDefault())),
                ZeroPower.BRAKE);
    }

    private static Map<DeviceName, RigWorld.Asked> asked(double arm, double roller) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(ARM, powered(MotorType.ULTRAPLANETARY_HD_HEX, arm));
        asked.put(ROLLER, powered(MotorType.ULTRAPLANETARY_HD_HEX, roller));
        return asked;
    }

    private static RigWorld run(RigWorld world, Map<DeviceName, RigWorld.Asked> asked, double seconds) {
        RigWorld now = world;
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            now = Valid.value(now.step(asked, LOOP));
        }
        return now;
    }

    @Test
    public void theExactRigsBatteryStartsAtTheFlattestVoltageAndDrainsAsTheRunGoesOn() {
        RigWorld world = RigWorld.of(anArmAndARoller(conditions(RigCondition.FLATTEST_VOLTS, 12.5)));

        assertEquals(12.5, world.volts(), 0);
        assertEquals(12.5, world.readings().volts(), 0);
        assertEquals(12.5 - 0.004 * 10, run(world, asked(0, 0), 10).volts(), 1e-9);
    }

    @Test
    public void aRollerAtFullPowerDipsTheBatteryAsItDrawsCurrentAndItRecoversAsTheRollerComesUpToSpeed() {
        RigWorld world = RigWorld.of(anArmAndARoller(conditions(RigCondition.DRAIN_VOLTS_PER_SECOND, 0)));

        double dipped = run(world, asked(0, 1), 0.04).volts();
        double recovered = run(world, asked(0, 1), 2).volts();

        assertTrue(dipped + " V", dipped < 11.5);
        assertEquals(12, recovered, 0.01);
        assertTrue(recovered + " V", recovered < 12);
    }

    @Test
    public void anArmStalledAtItsStopHoldsTheBatteryDownAndItsMotorGetsTheVoltageTheBatteryIsAt() {
        RigWorld world = RigWorld.of(anArmAndARoller(conditions(RigCondition.DRAIN_VOLTS_PER_SECOND, 0)));

        RigWorld stalled = run(world, asked(1, 0), 3);

        assertEquals(HardStop.UPPER, stalled.arms().get(0).stop());
        assertEquals(12 / (1 + 0.1 * 8.5 / 12), stalled.volts(), 1e-6);
        assertEquals(8.5 / (1 + 0.1 * 8.5 / 12), stalled.arms().get(0).amps(), 1e-6);
    }

    @Test
    public void theExactRigsLoopHoldsSteadyAtItsPeriod() {
        RigWorld world = RigWorld.of(anArmAndARoller(conditions(RigCondition.LOOP_SECONDS, 0.03)));

        for (int loop = 0; loop < 50; loop++) {
            assertEquals(0.03, world.loop().value(), 0);
            assertEquals(0.03, world.readings().loopSeconds(), 0);
            world = Valid.value(world.step(asked(0, 0), world.loop()));
        }
    }

    private static List<Double> loops(RigWorld world, int count) {
        List<Double> loops = new ArrayList<>();
        RigWorld now = world;
        for (int loop = 0; loop < count; loop++) {
            loops.add(now.loop().value());
            now = Valid.value(now.step(asked(0, 0), now.loop()));
        }
        return loops;
    }

    @Test
    public void aSeededRigsLoopVariesWithTheOddHiccupAndNeverBeyondItsBounds() {
        List<Double> loops = loops(RigWorld.seeded(anArmAndARoller(RigConditions.defaults()), 7), 500);

        Set<Double> different = new HashSet<>(loops);
        assertTrue(different.size() + " loops", different.size() > 100);
        int hiccups = 0;
        for (double loop : loops) {
            assertTrue(loop + " s", loop >= 0.015 && loop <= 0.2);
            if (loop > 0.08) {
                hiccups++;
            }
        }
        assertTrue(hiccups + " hiccups", hiccups > 0 && hiccups < 30);
    }

    @Test
    public void theSameSeedDrawsTheSameRigAndAnotherSeedAnother() {
        Rig rig = anArmAndARoller(RigConditions.defaults());
        RigWorld seven = run(RigWorld.seeded(rig, 7), asked(0.5, 1), 0.5);
        RigWorld sevenAgain = run(RigWorld.seeded(rig, 7), asked(0.5, 1), 0.5);
        RigWorld eight = run(RigWorld.seeded(rig, 8), asked(0.5, 1), 0.5);

        assertEquals(seven.readings(), sevenAgain.readings());
        assertEquals(loops(RigWorld.seeded(rig, 7), 50), loops(RigWorld.seeded(rig, 7), 50));
        assertNotEquals(seven.readings(), eight.readings());
        assertNotEquals(loops(RigWorld.seeded(rig, 7), 50), loops(RigWorld.seeded(rig, 8), 50));
    }

    @Test
    public void aSeedStartsTheBatterySomewhereFromFlattestToFreshest() {
        Rig rig = anArmAndARoller(RigConditions.defaults());
        Set<Double> starts = new HashSet<>();
        for (long seed = 1; seed <= 20; seed++) {
            double volts = RigWorld.seeded(rig, seed).volts();
            assertTrue(volts + " V", volts >= 12 && volts <= 13.8);
            starts.add(volts);
        }
        assertEquals(20, starts.size());
    }

    @Test
    public void aSeedStraysEachMotorizedMechanismsTorqueSpeedAndMassWithinTheSpreadEachItsOwnWay() {
        Rig rig = anArmAndARoller(conditions(RigCondition.SPREAD, 0.2));

        for (long seed = 1; seed <= 20; seed++) {
            List<RigWorld.Strayed> strays = RigWorld.seeded(rig, seed).strays();
            assertEquals(2, strays.size());
            assertEquals("arm", strays.get(0).name().name());
            assertEquals("roller", strays.get(1).name().name());
            for (RigWorld.Strayed strayed : strays) {
                Stray stray = strayed.stray();
                for (double factor : new double[] {stray.torque(), stray.speed(), stray.mass()}) {
                    assertTrue(factor + "", factor >= 0.8 && factor <= 1.2);
                }
            }
            assertNotEquals(strays.get(0).stray(), strays.get(1).stray());
        }
        assertEquals(
                List.of(
                        new RigWorld.Strayed(Valid.value(MechanismName.of("arm")), Stray.none()),
                        new RigWorld.Strayed(Valid.value(MechanismName.of("roller")), Stray.none())),
                RigWorld.of(rig).strays());
    }

    @Test
    public void aRollerStrayedSpinsUpToItsStrayedFreeSpeed() {
        Rig rig = anArmAndARoller(conditions(
                RigCondition.SPREAD, 0.2, RigCondition.RESISTANCE_OHMS, 0, RigCondition.DRAIN_VOLTS_PER_SECOND, 0));
        RigWorld world = RigWorld.seeded(rig, 7);
        Stray stray = world.strays().get(1).stray();

        double rpm = run(world, asked(0, 1), 3).rollers().get(0).rpm();

        assertEquals(1200 * stray.speed() * world.volts() / 12, rpm, 0.5);
        assertNotEquals(1200, rpm, 1);
    }

    private static Rig aMecanumAndAnArm(RigConditions conditions) {
        Arm arm = Valid.value(Arm.of(RevMotor.HD_HEX, Map.of(), ARM, RaiseDirection.RAISES));
        return Valid.value(Rig.of(
                List.of(
                        new Rig.DrivetrainMechanism(
                                Valid.value(MechanismName.of("drivetrain")),
                                RigDrivetrain.byDefault(DriveLayout.MECANUM)),
                        new Rig.ArmMechanism(Valid.value(MechanismName.of("arm")), arm)),
                conditions));
    }

    private static Map<DeviceName, RigWorld.Asked> forward(double power) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        for (String wheel : new String[] {"leftFront", "rightFront"}) {
            asked.put(Valid.value(DeviceName.of(wheel)), powered(MotorType.ULTRAPLANETARY_HD_HEX, -power));
        }
        for (String wheel : new String[] {"leftBack", "rightBack"}) {
            asked.put(Valid.value(DeviceName.of(wheel)), powered(MotorType.ULTRAPLANETARY_HD_HEX, power));
        }
        return asked;
    }

    @Test
    public void aDrivetrainSetOffAtFullPowerDipsTheBatteryAndItRecoversAsTheDrivetrainComesUpToSpeed() {
        RigWorld world = RigWorld.of(aMecanumAndAnArm(conditions(RigCondition.DRAIN_VOLTS_PER_SECOND, 0)));

        double dipped = run(world, forward(1), 0.04).volts();
        double recovered = run(world, forward(1), 3).volts();

        assertTrue(dipped + " V", dipped < 11);
        assertEquals(12, recovered, 0.01);
    }

    @Test
    public void aSeedStraysADrivetrainAsOneMechanismInTheOrderOfTheRig() {
        Rig rig = aMecanumAndAnArm(conditions(RigCondition.SPREAD, 0.2));

        List<RigWorld.Strayed> strays = RigWorld.seeded(rig, 3).strays();

        assertEquals(2, strays.size());
        assertEquals("drivetrain", strays.get(0).name().name());
        assertEquals("arm", strays.get(1).name().name());
        assertNotEquals(Stray.none(), strays.get(0).stray());
    }

    @Test
    public void aDrivetrainStrayedDrivesAtItsStrayedFreeSpeed() {
        Rig rig = aMecanumAndAnArm(conditions(
                RigCondition.SPREAD, 0.2, RigCondition.RESISTANCE_OHMS, 0, RigCondition.DRAIN_VOLTS_PER_SECOND, 0));
        RigWorld world = RigWorld.seeded(rig, 7);
        Stray stray = world.strays().get(0).stray();

        double speed = run(world, forward(1), 4).drivetrains().get(0).forward();

        assertEquals(1.1780972 * stray.speed() * world.volts() / 12, speed, 1e-3);
        assertNotEquals(1.1780972, speed, 1e-3);
    }
}
