package org.firstinspires.ftc.teamcode.fakes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.exception.TargetPositionNotSetException;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.util.List;
import org.firstinspires.ftc.teamcode.simcore.HubPort;
import org.firstinspires.ftc.teamcode.simcore.TargetTolerance;
import org.firstinspires.ftc.teamcode.simcore.Written;
import org.junit.Test;

public class FakeDcMotorExTest {
    private static final String FAKE = "org.firstinspires.ftc.teamcode.fakes.FakeDcMotorEx";

    private static StackTraceElement frame(String className, String method) {
        return new StackTraceElement(className, method, null, 0);
    }

    @Test
    public void theWriterIsTheFirstClassOutsideTheFake() {
        StackTraceElement[] frames = {
            frame(FAKE, "caller"), frame(FAKE, "setPower"), frame("org.example.Wheels", "set"),
        };

        assertEquals("org.example.Wheels", FakeDcMotorEx.callerOutside(frames, FAKE));
    }

    @Test
    public void anExtraHopInsideTheFakeDoesNotMakeTheFakeTheWriter() {
        StackTraceElement[] frames = {
            frame(FAKE, "caller"), frame(FAKE, "setPower"), frame(FAKE, "stop"), frame("org.example.Wheels", "set"),
        };

        assertEquals("org.example.Wheels", FakeDcMotorEx.callerOutside(frames, FAKE));
    }

    @Test
    public void aStackWithNobodyOutsideTheFakeNamesNobody() {
        StackTraceElement[] frames = {frame(FAKE, "caller"), frame(FAKE, "setPower")};

        assertEquals("unknown", FakeDcMotorEx.callerOutside(frames, FAKE));
    }

    @Test
    public void aMotorRecordsTheClassThatWroteIt() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        motor.setPower(1);

        assertEquals(List.of(FakeDcMotorExTest.class.getName()), motor.powerSetBy);
    }

    @Test
    public void writingThroughALambdaStillNamesTheEnclosingClass() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        ((Runnable) () -> motor.setPower(1)).run();

        assertEquals(List.of(FakeDcMotorExTest.class.getName()), motor.powerSetBy);
    }

    private static final String SDK_LYNX =
            "the SDK's LynxDcMotorController.setMotorVelocity (Hardware 11.2.1) switches the motor to"
                    + " RUN_USING_ENCODER unless it is in RUN_TO_POSITION";

    @Test
    public void writingAVelocityRunsTheMotorOnItsEncoderAsTheSdkDoes() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        motor.setVelocity(300);

        assertEquals(SDK_LYNX, DcMotor.RunMode.RUN_USING_ENCODER, motor.getMode());
    }

    @Test
    public void writingAVelocityLeavesRunToPositionAlone() {
        FakeDcMotorEx motor = new FakeDcMotorEx();
        motor.setTargetPosition(300);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        motor.setVelocity(300);

        assertEquals(SDK_LYNX, DcMotor.RunMode.RUN_TO_POSITION, motor.getMode());
    }

    @Test
    public void theHubIsGivenWhicheverWasWrittenLast() {
        FakeDcMotorEx motor = new FakeDcMotorEx();
        assertEquals(new Written.Powered(0), motor.written());

        motor.setVelocity(300);
        assertEquals(new Written.AtVelocity(300), motor.written());

        motor.setPower(0.2);
        assertEquals(new Written.Powered(0.2), motor.written());
    }

    private static final String SDK_TARGET =
            "the SDK's DcMotorImplEx (RobotCore 11.2.1) starts at LynxConstants.DEFAULT_TARGET_POSITION_TOLERANCE, 5,"
                    + " and sends the tolerance with each setTargetPosition, which LynxSetMotorTargetPositionCommand"
                    + " refuses outside 0 to 65535";

    @Test
    public void aMotorsTargetToleranceStartsAtTheSdksDefault() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        assertEquals(SDK_TARGET, 5, motor.getTargetPositionTolerance());
        assertEquals(SDK_TARGET, new HubPort.Target(0, TargetTolerance.sdkDefault()), motor.target());
    }

    @Test
    public void theHubIsGivenTheToleranceSetWhenTheTargetWasSet() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        motor.setTargetPositionTolerance(20);
        motor.setTargetPosition(300);
        motor.setTargetPositionTolerance(40);

        assertEquals(SDK_TARGET, 40, motor.getTargetPositionTolerance());
        assertEquals(SDK_TARGET, 300, motor.getTargetPosition());
        assertEquals(SDK_TARGET, 20, motor.target().tolerance().ticks());
        assertEquals(SDK_TARGET, 300, motor.target().ticks());
    }

    @Test
    public void aTargetSetWithAToleranceTheHubCannotCarryIsRefusedNamingTheRule() {
        FakeDcMotorEx motor = new FakeDcMotorEx();
        motor.setTargetPositionTolerance(-1);

        IllegalArgumentException refused =
                assertThrows(IllegalArgumentException.class, () -> motor.setTargetPosition(300));

        assertEquals(
                SDK_TARGET, "a target position's tolerance is from 0 to 65535 ticks, not -1", refused.getMessage());
    }

    @Test
    public void aMotorIsBusyAsItsHubSaysWhenAsked() {
        FakeDcMotorEx motor = new FakeDcMotorEx();
        assertFalse(motor.isBusy());
        boolean[] atTarget = {false};

        motor.busyAsTheHubSays(() -> !atTarget[0]);

        assertTrue(motor.isBusy());
        atTarget[0] = true;
        assertFalse(motor.isBusy());
    }

    private static final String SDK_ENABLE =
            "the SDK's LynxDcMotorController.setMotorMode (Hardware 11.2.1) reissues the power with forceUpdate,"
                    + " whose internalSetMotorEnable sends an enable unless one went out in the last 500 ms, as"
                    + " LastKnown keeps it; the hub NACKs it MOTOR_NOT_CONFIG_BEFORE_ENABLED, and handleException"
                    + " rethrows the TargetPositionNotSetException out of setMode, or, inside those 500 ms, out of"
                    + " the first power, velocity or enable written once they have passed";

    @Test
    public void switchingToRunToPositionBeforeAnyTargetIsSetFailsAtThatCallWithTheSdksMessage() {
        FakeDcMotorEx motor = new FakeDcMotorEx();

        TargetPositionNotSetException refused = assertThrows(
                SDK_ENABLE, TargetPositionNotSetException.class, () -> motor.setMode(DcMotor.RunMode.RUN_TO_POSITION));

        assertEquals(
                SDK_ENABLE,
                "Failed to enable motor. You must set a target position before switching to RUN_TO_POSITION mode",
                refused.getMessage());
    }

    @Test
    public void aTargetSetBeforeSwitchingToRunToPositionLetsTheMotorRun() {
        FakeDcMotorEx motor = new FakeDcMotorEx();
        motor.setTargetPosition(0);

        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(0.6);

        assertEquals(SDK_ENABLE, DcMotor.RunMode.RUN_TO_POSITION, motor.getMode());
    }
}
