package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import org.junit.Test;

public class ConstantsTest {
    private static final String REV_HD_HEX = "REV's HD Hex Motor: 6000 rpm and 0.4 A free, 0.105 N m and 8.5 A at"
            + " stall on 12 V, 28 counts a turn at the motor, https://docs.revrobotics.com/duo-build/motion/motors/hd-hex-motor;"
            + " kV is its back-EMF, 12 V less its free current through the winding, over its free speed";
    private static final String REGINALDS_FRONT_WHEEL = "fitted to Reginald's front flywheel stepped alone from rest to"
            + " 1200 ticks/s on the hub's own loop (p=10 i=3 LegacyPID), kept as"
            + " TeamCode/src/test/resources/org/firstinspires/ftc/teamcode/sim/flywheel-step/: kS is the wheel's"
            + " friction, kA its inertia, and the sag how far the battery fell while it drew current; the back wheel"
            + " was not connected and is taken to be the same";

    private static void assertRejected(String rule, Checked<?> checked) {
        String said = checked.fold(value -> "accepted " + value, reason -> reason);
        assertTrue(said, checked instanceof Checked.Rejected && said.contains(rule));
    }

    private static Map<Constant, Double> set(Object... pairs) {
        Map<Constant, Double> set = new EnumMap<>(Constant.class);
        for (int i = 0; i < pairs.length; i += 2) {
            set.put((Constant) pairs[i], ((Number) pairs[i + 1]).doubleValue());
        }
        return set;
    }

    @Test
    public void aRetiredConstantsNameIsKeptAndNoConstantTakesItAgain() {
        List<String> retired = Constant.retired();

        assertTrue(retired.containsAll(List.of("launch_throw", "turntable_speed")));
        for (Constant constant : Constant.values()) {
            assertFalse(constant.asked() + " was retired and is never used again", retired.contains(constant.asked()));
        }
    }

    private static Checked<Constants> of(Object... pairs) {
        return Constants.of(set(pairs));
    }

    @Test
    public void everyConstantStartsAtTheValueTheSimulatorWasBuiltWith() {
        Constants built = Constants.defaults();

        assertEquals(Noise.MOTOR_SPREAD, built.value(Constant.MOTOR_SPREAD), 0);
        assertEquals(Noise.FLATTEST_VOLTS, built.value(Constant.FLATTEST_VOLTS), 0);
        assertEquals(Noise.FRESHEST_VOLTS, built.value(Constant.FRESHEST_VOLTS), 0);
        assertEquals(Noise.SAG_VOLTS_PER_POWER, built.value(Constant.SAG_VOLTS_PER_POWER), 0);
        assertEquals(Noise.DRAIN_VOLTS_PER_SECOND, built.value(Constant.DRAIN_VOLTS_PER_SECOND), 0);
        assertEquals(Noise.LEAST_TRACTION_G, built.value(Constant.LEAST_TRACTION_G), 0);
        assertEquals(Noise.MOST_TRACTION_G, built.value(Constant.MOST_TRACTION_G), 0);
        assertEquals(Noise.SET_DOWN_INCHES, built.value(Constant.SET_DOWN_INCHES), 0);
        assertEquals(Noise.SET_DOWN_RADIANS, Math.toRadians(built.value(Constant.SET_DOWN_DEGREES)), 0);
        assertEquals(Noise.LOOP_SECONDS, built.value(Constant.LOOP_SECONDS), 0);
        assertEquals(Noise.LOOP_SPREAD, built.value(Constant.LOOP_SPREAD), 0);
        assertEquals(Noise.LEAST_LOOP_SECONDS, built.value(Constant.LEAST_LOOP_SECONDS), 0);
        assertEquals(Noise.HICCUP_CHANCE, built.value(Constant.HICCUP_CHANCE), 0);
        assertEquals(Noise.SHORTEST_HICCUP_SECONDS, built.value(Constant.SHORTEST_HICCUP_SECONDS), 0);
        assertEquals(Noise.LONGEST_HICCUP_SECONDS, built.value(Constant.LONGEST_HICCUP_SECONDS), 0);

        for (Constant constant : Constant.values()) {
            assertEquals(constant.name(), constant.byDefault(), built.value(constant), 0);
        }
        assertTrue("nothing changed: " + built.changed(), built.changed().isEmpty());
        assertTrue(built.asBuilt());
    }

    @Test
    public void reginaldsPhysicalTruthAsBuiltIsTheTunedDriveWithTheDeadWheelsWhereTheyNowSit() {
        Constants built = Constants.defaults();

        assertEquals(0.9891921306123841, built.value(Constant.DRIVE_KS_VOLTS), 0);
        assertEquals(0.2358092252159611, built.value(Constant.DRIVE_KV_VOLT_SECONDS_PER_IN), 0);
        assertEquals(0.09202969466940081, built.value(Constant.DRIVE_KA_VOLT_SECONDS_SQUARED_PER_IN), 0);
        assertEquals(13.751919701544644, built.value(Constant.TRACK_WIDTH_IN), 0);
        assertEquals(1.1829409108696243, built.value(Constant.LATERAL_MULTIPLIER), 0);
        assertEquals(15, built.value(Constant.MASS_KG), 0);
        assertEquals(0.0005433029, built.value(Constant.DEAD_WHEEL_IN_PER_TICK), 0);
        assertEquals(-0.25, built.value(Constant.PARALLEL_DEAD_WHEEL_Y_IN), 0);
        assertEquals(-3.5, built.value(Constant.PERPENDICULAR_DEAD_WHEEL_X_IN), 0);
    }

    @Test
    public void reginaldsSpindexerAsBuiltTurnsItsSpinnerAtAboutARevolutionASecondAndRaisesItsRampThirtyFiveDegrees() {
        Constants built = Constants.defaults();

        assertEquals(59.5, built.value(Constant.SPINNER_FULL_SPEED_RPM), 0);
        assertEquals(0.168, built.value(Constant.RAMP_SECONDS_PER_60_DEGREES), 0);
        assertEquals(35, built.value(Constant.RAMP_UP_DEGREES), 0);
        assertEquals(Constant.Group.SPINDEXER, Constant.RAMP_UP_DEGREES.group());
    }

    @Test
    public void reginaldsFlywheelsAsBuiltSpinUpAsItsFrontWheelDidOnTheBench() {
        Constants built = Constants.defaults();

        for (Constant kS : List.of(Constant.FLYWHEEL_FRONT_KS_VOLTS, Constant.FLYWHEEL_BACK_KS_VOLTS)) {
            assertEquals(REGINALDS_FRONT_WHEEL, 2.69, built.value(kS), 0);
        }
        for (Constant kV : List.of(
                Constant.FLYWHEEL_FRONT_KV_VOLT_SECONDS_PER_TICK, Constant.FLYWHEEL_BACK_KV_VOLT_SECONDS_PER_TICK)) {
            assertEquals(REV_HD_HEX, 0.004084, built.value(kV), 0);
        }
        for (Constant kA : List.of(
                Constant.FLYWHEEL_FRONT_KA_VOLT_SECONDS_SQUARED_PER_TICK,
                Constant.FLYWHEEL_BACK_KA_VOLT_SECONDS_SQUARED_PER_TICK)) {
            assertEquals(REGINALDS_FRONT_WHEEL, 0.00386, built.value(kA), 0);
        }
        assertEquals(REGINALDS_FRONT_WHEEL, 0.15, built.value(Constant.FLYWHEEL_SAG_VOLTS_PER_VOLT), 0);
        assertEquals(REV_HD_HEX, 28, built.value(Constant.FLYWHEEL_TICKS_PER_TURN), 0);
        assertEquals(3.78, built.value(Constant.FLYWHEEL_FRONT_DIAMETER_IN), 0);
        assertEquals(3.78, built.value(Constant.FLYWHEEL_BACK_DIAMETER_IN), 0);
        assertEquals(Constant.Group.LAUNCHER, Constant.FLYWHEEL_TICKS_PER_TURN.group());
        assertEquals(Constant.Group.LAUNCHER, Constant.FLYWHEEL_SAG_VOLTS_PER_VOLT.group());
    }

    @Test
    public void reginaldsLauncherSitsAsTheLaunchSimsDoesAtTheOldLaunchersExit() {
        Constants built = Constants.defaults();

        assertEquals(14, built.value(Constant.LAUNCHER_HEIGHT_IN), 0);
        assertEquals(-3.26, built.value(Constant.LAUNCHER_FORWARD_IN), 0);
        assertEquals(0, built.value(Constant.LAUNCHER_LEFT_IN), 0);
        assertEquals(70, built.value(Constant.LAUNCHER_PITCH_DEGREES), 0);
        assertEquals(0, built.value(Constant.LAUNCHER_ROLL_DEGREES), 0);
        assertEquals(Constant.Group.LAUNCH, Constant.LAUNCHER_PITCH_DEGREES.group());
    }

    @Test
    public void theHdHexsBackEmfAsBuiltTurnsItSixThousandRpmFreeOfAnyWheelOnTwelveVolts() {
        Constants built = Constants.defaults();
        double freeCurrentThroughTheWindingVolts = 0.4 * 12 / 8.5;
        double free = (12 - freeCurrentThroughTheWindingVolts)
                / built.value(Constant.FLYWHEEL_FRONT_KV_VOLT_SECONDS_PER_TICK);

        assertEquals(REV_HD_HEX, 6000, free / built.value(Constant.FLYWHEEL_TICKS_PER_TURN) * 60, 1);
    }

    @Test
    public void everyConstantSaysWhatItIsInWhatUnitAndWhereItMayGo() {
        for (Constant constant : Constant.values()) {
            assertFalse(constant.name(), constant.label().isBlank());
            assertFalse(constant.name(), constant.unit().isBlank());
            assertFalse(constant.name(), constant.says().isBlank());
            assertFalse(constant.name(), constant.group().label().isBlank());
            assertFalse(constant.name(), constant.group().says().isBlank());
            assertTrue(constant.name() + " is at least its least", constant.byDefault() >= constant.least());
            assertTrue(constant.name() + " is at most its most", constant.byDefault() <= constant.most());
            assertTrue(constant.name() + " has room to move", constant.least() < constant.most());
        }
    }

    @Test
    public void aConstantIsNamedByWhatItIsAskedForAsAndByNothingElse() {
        for (Constant constant : Constant.values()) {
            assertSame(constant, Valid.value(Constant.named(constant.asked())));
        }
        assertEquals("set_down_degrees", Constant.SET_DOWN_DEGREES.asked());
        assertRejected("set_down_degrees", Constant.named("gravity"));
        assertRejected("'gravity'", Constant.named("gravity"));
        assertRejected("'SET_DOWN_DEGREES'", Constant.named("SET_DOWN_DEGREES"));
    }

    @Test
    public void aValueOutsideItsRangeIsRefusedSayingWhichConstantAndWhatItsRangeIs() {
        for (Constant constant : Constant.values()) {
            for (double wrong : List.of(
                    Math.nextDown(constant.least()),
                    Math.nextUp(constant.most()),
                    Double.NaN,
                    Double.POSITIVE_INFINITY,
                    Double.NEGATIVE_INFINITY)) {
                Checked<Constants> refused = of(constant, wrong);
                assertRejected(constant.label(), refused);
                assertRejected(String.valueOf(constant.least()), refused);
                assertRejected(String.valueOf(constant.most()), refused);
                assertRejected(String.valueOf(wrong), refused);
            }
        }
    }

    @Test
    public void aValueAtEitherEndOfItsRangeIsTaken() {
        for (Constant constant : List.of(Constant.MOTOR_SPREAD, Constant.SET_DOWN_DEGREES, Constant.LOOP_SPREAD)) {
            assertEquals(
                    constant.least(),
                    Valid.value(of(constant, constant.least())).value(constant),
                    0);
            assertEquals(
                    constant.most(), Valid.value(of(constant, constant.most())).value(constant), 0);
        }
    }

    @Test
    public void theEndsOfARangeASeedDrawsFromMustBeTheRightWayRound() {
        assertRejected("Flattest battery", of(Constant.FLATTEST_VOLTS, 13.9));
        assertRejected("freshest battery", of(Constant.FLATTEST_VOLTS, 13.9));
        assertRejected("13.9 V against 13.8 V", of(Constant.FLATTEST_VOLTS, 13.9));
        assertRejected("Least traction", of(Constant.LEAST_TRACTION_G, 0.7));
        assertRejected("Shortest loop", of(Constant.LEAST_LOOP_SECONDS, 0.04));
        assertRejected("Loop period", of(Constant.LOOP_SECONDS, 0.09));
        assertRejected("Shortest hiccup", of(Constant.SHORTEST_HICCUP_SECONDS, 0.3));

        assertEquals(
                13,
                Valid.value(of(Constant.FLATTEST_VOLTS, 13, Constant.FRESHEST_VOLTS, 13))
                        .value(Constant.FRESHEST_VOLTS),
                0);
    }

    @Test
    public void noWheelMayTurnFasterThanTheChassisMayMoveWhereverTheDriveAndItsNoiseAreSet() {
        Checked<Constants> tooFast = of(
                Constant.DRIVE_KV_VOLT_SECONDS_PER_IN,
                0.2,
                Constant.DRIVE_KS_VOLTS,
                0,
                Constant.FRESHEST_VOLTS,
                20,
                Constant.MOTOR_SPREAD,
                0.5);

        assertRejected("at most 180.0 in/s", tooFast);
        assertRejected("not 200.0", tooFast);
        assertTrue(
                of(
                                Constant.DRIVE_KV_VOLT_SECONDS_PER_IN,
                                0.25,
                                Constant.DRIVE_KS_VOLTS,
                                0,
                                Constant.FRESHEST_VOLTS,
                                20,
                                Constant.MOTOR_SPREAD,
                                0.5)
                        instanceof Checked.Ok);
    }

    @Test
    public void bothEndsOfARangeMoveTogetherInOneSet() {
        Constants grippier = Valid.value(of(Constant.LEAST_TRACTION_G, 0.7, Constant.MOST_TRACTION_G, 0.9));

        assertEquals(0.7, grippier.value(Constant.LEAST_TRACTION_G), 0);
        assertEquals(0.9, grippier.value(Constant.MOST_TRACTION_G), 0);
    }

    @Test
    public void whatChangedIsWhatDiffersFromTheValueAsBuiltInTheOrderTheyAreListed() {
        Constants changed = Valid.value(of(
                Constant.SET_DOWN_DEGREES,
                20,
                Constant.MOTOR_SPREAD,
                Noise.MOTOR_SPREAD,
                Constant.SAG_VOLTS_PER_POWER,
                0.3));

        assertEquals(
                List.of(Constant.SAG_VOLTS_PER_POWER, Constant.SET_DOWN_DEGREES),
                List.copyOf(changed.changed().keySet()));
        assertEquals(0.3, changed.changed().get(Constant.SAG_VOLTS_PER_POWER), 0);
        assertEquals(20, changed.changed().get(Constant.SET_DOWN_DEGREES), 0);
        assertFalse(changed.asBuilt());
        assertEquals(Noise.MOTOR_SPREAD, changed.value(Constant.MOTOR_SPREAD), 0);
        assertEquals(Noise.LOOP_SECONDS, changed.value(Constant.LOOP_SECONDS), 0);
    }

    @Test
    public void twoSetsOfTheSameValuesAreTheSame() {
        assertEquals(Constants.defaults(), Valid.value(of()));
        assertEquals(
                Constants.defaults(),
                Valid.value(of(Constant.SET_DOWN_DEGREES, Constant.SET_DOWN_DEGREES.byDefault())));
        assertEquals(Valid.value(of(Constant.SET_DOWN_DEGREES, 20)), Valid.value(of(Constant.SET_DOWN_DEGREES, 20)));
        assertEquals(
                Valid.value(of(Constant.SET_DOWN_DEGREES, 20)).hashCode(),
                Valid.value(of(Constant.SET_DOWN_DEGREES, 20)).hashCode());
        assertFalse(Constants.defaults().equals(Valid.value(of(Constant.SET_DOWN_DEGREES, 20))));
    }

    @Test
    public void whatASetIsHandedIsNotWhatItHolds() {
        Map<Constant, Double> handed = set(Constant.SET_DOWN_DEGREES, 20);
        Constants constants = Valid.value(Constants.of(handed));
        handed.put(Constant.SET_DOWN_DEGREES, 30.0);
        constants.changed().put(Constant.SET_DOWN_DEGREES, 40.0);

        assertEquals(20, constants.value(Constant.SET_DOWN_DEGREES), 0);
    }
}
