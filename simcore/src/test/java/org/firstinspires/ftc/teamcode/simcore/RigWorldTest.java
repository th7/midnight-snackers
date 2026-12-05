package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.junit.Test;

public class RigWorldTest {
    private static final Seconds LOOP = Valid.value(Seconds.of(0.02));
    private static final DeviceName ARM = Valid.value(DeviceName.of("arm"));

    private static Rig rigOf(RevMotor motor, ArmDirection direction) {
        return rigOf(motor, direction, new HashMap<>());
    }

    private static Rig rigOf(RevMotor motor, ArmDirection direction, Map<ArmValue, Double> values) {
        Arm arm = Valid.value(Arm.of(motor, values, ARM, direction));
        return Valid.value(Rig.of(List.of(new Rig.ArmMechanism(Valid.value(MechanismName.of("arm")), arm))));
    }

    private static Map<DeviceName, RigWorld.Asked> powered(MotorType type, double power, ZeroPower zeroPower) {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                ARM,
                new RigWorld.Asked(
                        new HubPort.Wrote(type, Sense.FORWARD, RunMode.RUN_WITHOUT_ENCODER, new Written.Powered(power)),
                        zeroPower));
        return asked;
    }

    private static RigWorld run(RigWorld world, Map<DeviceName, RigWorld.Asked> asked, double seconds) {
        RigWorld now = world;
        for (int loop = 0; loop < Math.round(seconds / LOOP.value()); loop++) {
            now = Valid.value(now.step(asked, LOOP));
        }
        return now;
    }

    private static RigWorld.Reading only(RigWorld world) {
        return world.readings().get(0);
    }

    @Test
    public void eachArmStartsStillAtItsStartAngleAgainstAStopIfItStartsAtOne() {
        RigWorld.Reading reading = only(RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES)));

        assertEquals("arm", reading.name().name());
        assertEquals(-30, reading.degrees(), 1e-9);
        assertEquals(0, reading.degreesPerSecond(), 0);
        assertEquals(0, reading.power(), 0);
        assertEquals(0, reading.amps(), 0);
        assertEquals(ArmStop.LOWER, reading.stop());
    }

    @Test
    public void halfPowerRaisesAnHdHexArmToItsUpperStopWhereItsCurrentClimbsToStallAtHalfTheBattery() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES)),
                powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE),
                3);

        assertEquals(ArmStop.UPPER, only(raised).stop());
        assertEquals(90, only(raised).degrees(), 1e-9);
        assertEquals(8.5 / 2, only(raised).amps(), 1e-9);
        assertEquals(0.5, only(raised).power(), 0);
    }

    @Test
    public void positivePowerRaisesAnArmSetToRaiseWhicheverWayTheSdkDeclaresItsMotorToTurn() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.CORE_HEX, ArmDirection.RAISES)),
                powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE),
                15);

        assertEquals(ArmStop.UPPER, only(raised).stop());
        assertEquals(1, only(raised).power(), 0);
    }

    @Test
    public void anArmLeftAtNoPowerBelowItsUpperStopFallsToItsLowerStop() {
        Map<ArmValue, Double> leaning = new HashMap<>();
        leaning.put(ArmValue.UPPER_STOP, 60.0);
        RigWorld world = RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES, leaning));
        RigWorld raised = run(world, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE), 3);

        RigWorld falling = run(raised, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0, ZeroPower.BRAKE), 0.2);
        RigWorld fallen = run(raised, powered(MotorType.ULTRAPLANETARY_HD_HEX, 0, ZeroPower.BRAKE), 10);

        assertEquals(ArmStop.NONE, only(falling).stop());
        assertTrue(only(falling).degreesPerSecond() + " deg/s", only(falling).degreesPerSecond() < 0);
        assertEquals(ArmStop.LOWER, only(fallen).stop());
        assertEquals(-30, only(fallen).degrees(), 1e-9);
        assertEquals(0, only(fallen).amps(), 1e-9);
    }

    @Test
    public void itsMotorReportsTheMotorShaftCountedAsTheSdkMotorTypeCountsIt() {
        RigWorld raised = run(
                RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES)),
                powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE),
                3);
        RigWorld core = run(
                RigWorld.of(rigOf(RevMotor.CORE_HEX, ArmDirection.RAISES)),
                powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE),
                15);

        Encoder hd = raised.reports(powered(MotorType.ULTRAPLANETARY_HD_HEX, 0.5, ZeroPower.BRAKE))
                .get(ARM);
        Encoder coreHex =
                core.reports(powered(MotorType.CORE_HEX, 1, ZeroPower.BRAKE)).get(ARM);

        assertEquals(60 * 28 * 120 / 360, hd.position());
        assertEquals(0, hd.velocity(), 0);
        assertEquals(60 * 288 * 120 / 360, coreHex.position());
    }

    @Test
    public void aMotorNotWrittenToIsLeftAtNoPower() {
        RigWorld world = RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES));

        RigWorld after = run(world, new HashMap<>(), 1);

        assertEquals(ArmStop.LOWER, only(after).stop());
        assertEquals(0, only(after).power(), 0);
    }

    @Test
    public void aRunModeTheHubCannotRunIsRefusedNamingTheRule() {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        asked.put(
                ARM,
                new RigWorld.Asked(
                        new HubPort.Wrote(
                                MotorType.ULTRAPLANETARY_HD_HEX,
                                Sense.FORWARD,
                                RunMode.RUN_TO_POSITION,
                                new Written.Powered(0.5)),
                        ZeroPower.BRAKE));

        String refused = RigWorld.of(rigOf(RevMotor.HD_HEX, ArmDirection.RAISES))
                .step(asked, LOOP)
                .fold(world -> "accepted", rule -> rule);

        assertTrue(refused, refused.startsWith("arm: the simulator does not run a motor in RUN_TO_POSITION yet"));
    }

    @Test
    public void theBatteryHoldsTwelveVoltsSteady() {
        assertEquals(12, RigWorld.BATTERY_VOLTS, 0);
    }
}
