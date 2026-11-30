package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.List;
import org.junit.Test;

public class DirectionsTest {
    @Test
    public void reginaldAsBuiltTakesPollenInOnPositivePower() {
        Directions built = Directions.reginalds();

        assertFalse(built.reversed(Mechanism.INTAKE));
        assertTrue(built.asBuilt());
        assertEquals("takes_in", Mechanism.INTAKE.way(built.reversed(Mechanism.INTAKE)));
    }

    @Test
    public void reversingTheIntakeMakesPositivePowerPushPollenOut() {
        Directions reversed = Directions.reginalds().with(Mechanism.INTAKE, true);

        assertTrue(reversed.reversed(Mechanism.INTAKE));
        assertFalse(reversed.asBuilt());
        assertNotEquals(Directions.reginalds(), reversed);
        assertEquals(Directions.reginalds(), reversed.with(Mechanism.INTAKE, false));
        assertEquals("intake pushes out on positive power", reversed.toString());
    }

    @Test
    public void aMechanismIsNamedAsTheDescriptionAsksForIt() {
        assertEquals(Mechanism.INTAKE, Valid.value(Mechanism.named("intake")));
        assertEquals(
                "a mechanism is left_front, right_front, left_back, right_back, intake, spinner, flywheel_front,"
                        + " flywheel_back, parallel_dead_wheel, perpendicular_dead_wheel, not 'outtake'",
                Mechanism.named("outtake").fold(found -> "found " + found, rule -> rule));
    }

    @Test
    public void reginaldsSpinnerAsBuiltTurnsClockwiseFromAboveOnPositivePower() {
        Directions reversed = Directions.reginalds().with(Mechanism.SPINNER, true);

        assertFalse(Directions.reginalds().reversed(Mechanism.SPINNER));
        assertEquals("turns_clockwise", Mechanism.SPINNER.way(false));
        assertEquals("Positive power turns it counterclockwise from above.", Mechanism.SPINNER.says(true));
        assertEquals("spinner turns counterclockwise on positive power", reversed.toString());
    }

    @Test
    public void aWayIsOneOfTheTwoTheMechanismHas() {
        assertEquals(false, Valid.value(Mechanism.INTAKE.reversedIf("takes_in")));
        assertEquals(true, Valid.value(Mechanism.INTAKE.reversedIf("pushes_out")));
        assertEquals(
                "the intake takes_in or pushes_out on positive power, not 'spins'",
                Mechanism.INTAKE.reversedIf("spins").fold(found -> "found " + found, rule -> rule));
    }

    @Test
    public void everyMechanismSaysWhatPositiveDriveDoesEachWay() {
        assertEquals(
                List.of("takes_in", "pushes_out"), List.of(Mechanism.INTAKE.way(false), Mechanism.INTAKE.way(true)));
        assertEquals("Positive power takes pollen in.", Mechanism.INTAKE.says(false));
        assertEquals("Positive power pushes pollen out.", Mechanism.INTAKE.says(true));
        assertEquals("Intake", Mechanism.INTAKE.label());
    }

    @Test
    public void reginaldsFlywheelsAsBuiltTurnCounterclockwiseSeenFromTheirShaftsOnPositivePower() {
        Directions reversed = Directions.reginalds().with(Mechanism.FLYWHEEL_FRONT, true);

        assertFalse(Directions.reginalds().reversed(Mechanism.FLYWHEEL_FRONT));
        assertFalse(Directions.reginalds().reversed(Mechanism.FLYWHEEL_BACK));
        assertEquals("turns_counterclockwise", Mechanism.FLYWHEEL_FRONT.way(false));
        assertEquals("turns_clockwise", Mechanism.FLYWHEEL_BACK.way(true));
        assertEquals("Front flywheel", Mechanism.FLYWHEEL_FRONT.label());
        assertEquals("Back flywheel", Mechanism.FLYWHEEL_BACK.label());
        assertEquals(
                "Positive power turns its motor counterclockwise, seen from its shaft.",
                Mechanism.FLYWHEEL_BACK.says(false));
        assertEquals("flywheel_front turns clockwise on positive power", reversed.toString());
    }

    @Test
    public void reginaldsDriveMotorsAsBuiltDriveTheFrontWheelsBackwardAndTheBackWheelsForwardOnPositivePower() {
        Directions reversed = Directions.reginalds().with(Mechanism.LEFT_FRONT, true);

        assertEquals("drives_backward", Mechanism.LEFT_FRONT.way(false));
        assertEquals("drives_backward", Mechanism.RIGHT_FRONT.way(false));
        assertEquals("drives_forward", Mechanism.LEFT_BACK.way(false));
        assertEquals("drives_forward", Mechanism.RIGHT_BACK.way(false));
        assertEquals("drives_backward", Mechanism.RIGHT_BACK.way(true));
        assertEquals("Left front", Mechanism.LEFT_FRONT.label());
        assertEquals("Right back", Mechanism.RIGHT_BACK.label());
        assertEquals("Positive power drives its wheel forward.", Mechanism.LEFT_BACK.says(false));
        assertEquals("Positive power drives its wheel backward.", Mechanism.LEFT_BACK.says(true));
        assertEquals("left_front drives forward on positive power", reversed.toString());
    }

    @Test
    public void reginaldsDeadWheelsAsBuiltCountDownAsTheRobotGoesForwardAndLeft() {
        Directions reversed = Directions.reginalds().with(Mechanism.PARALLEL_DEAD_WHEEL, true);

        assertFalse(Directions.reginalds().reversed(Mechanism.PARALLEL_DEAD_WHEEL));
        assertFalse(Directions.reginalds().reversed(Mechanism.PERPENDICULAR_DEAD_WHEEL));
        assertEquals("counts_down_going_forward", Mechanism.PARALLEL_DEAD_WHEEL.way(false));
        assertEquals("counts_up_going_forward", Mechanism.PARALLEL_DEAD_WHEEL.way(true));
        assertEquals("counts_down_going_left", Mechanism.PERPENDICULAR_DEAD_WHEEL.way(false));
        assertEquals("counts_up_going_left", Mechanism.PERPENDICULAR_DEAD_WHEEL.way(true));
        assertEquals("Parallel dead wheel", Mechanism.PARALLEL_DEAD_WHEEL.label());
        assertEquals("Perpendicular dead wheel", Mechanism.PERPENDICULAR_DEAD_WHEEL.label());
        assertEquals("Its count falls as the robot goes forward.", Mechanism.PARALLEL_DEAD_WHEEL.says(false));
        assertEquals("Its count rises as the robot goes left.", Mechanism.PERPENDICULAR_DEAD_WHEEL.says(true));
        assertEquals("parallel_dead_wheel counts up going forward", reversed.toString());
        assertEquals(
                "the perpendicular dead wheel counts_down_going_left or counts_up_going_left, not 'spins'",
                Mechanism.PERPENDICULAR_DEAD_WHEEL.reversedIf("spins").fold(found -> "found " + found, rule -> rule));
    }
}
