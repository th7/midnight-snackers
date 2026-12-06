package org.firstinspires.ftc.teamcode.fakes;

import com.qualcomm.robotcore.exception.TargetPositionNotSetException;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.simcore.HubPort;
import org.firstinspires.ftc.teamcode.simcore.TargetTolerance;
import org.firstinspires.ftc.teamcode.simcore.Written;

public class FakeDcMotorEx implements DcMotorEx {
    public final List<String> powerSetBy = new ArrayList<>();

    public double power = 0;
    public double commandedVelocity = 0;
    public double measuredVelocity = 0;
    public int currentPosition = 0;
    public int targetPosition = 0;
    private BooleanSupplier busy = () -> false;
    private int targetPositionTolerance = TargetTolerance.sdkDefault().ticks();
    private HubPort.Target target = new HubPort.Target(0, TargetTolerance.sdkDefault());
    private boolean targetSent = false;
    private RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
    private Direction direction = Direction.FORWARD;
    private ZeroPowerBehavior zeroPowerBehavior = ZeroPowerBehavior.UNKNOWN;
    private boolean enabled = true;
    private boolean velocityWrittenLast = false;
    private final MotorConfigurationType type;

    public FakeDcMotorEx() {
        this(null);
    }

    public FakeDcMotorEx(MotorConfigurationType type) {
        this.type = type;
    }

    @Override
    public void setMotorEnable() {
        enabled = true;
    }

    @Override
    public void setMotorDisable() {
        enabled = false;
    }

    @Override
    public boolean isMotorEnabled() {
        return enabled;
    }

    @Override
    public void setVelocity(double angularRate) {
        commandedVelocity = angularRate;
        velocityWrittenLast = true;
        if (mode != RunMode.RUN_TO_POSITION) {
            mode = RunMode.RUN_USING_ENCODER;
        }
    }

    @Override
    public void setVelocity(double angularRate, AngleUnit unit) {
        setVelocity(angularRate);
    }

    public Written written() {
        return velocityWrittenLast ? new Written.AtVelocity(commandedVelocity) : new Written.Powered(power);
    }

    @Override
    public double getVelocity() {
        return measuredVelocity;
    }

    @Override
    public double getVelocity(AngleUnit unit) {
        return measuredVelocity;
    }

    @Override
    public void setPIDCoefficients(RunMode mode, PIDCoefficients pidCoefficients) {}

    @Override
    public void setPIDFCoefficients(RunMode mode, PIDFCoefficients pidfCoefficients) {}

    @Override
    public void setVelocityPIDFCoefficients(double p, double i, double d, double f) {}

    @Override
    public void setPositionPIDFCoefficients(double p) {}

    @Override
    public PIDCoefficients getPIDCoefficients(RunMode mode) {
        return new PIDCoefficients();
    }

    @Override
    public PIDFCoefficients getPIDFCoefficients(RunMode mode) {
        return new PIDFCoefficients();
    }

    @Override
    public void setTargetPositionTolerance(int tolerance) {
        targetPositionTolerance = tolerance;
    }

    @Override
    public int getTargetPositionTolerance() {
        return targetPositionTolerance;
    }

    public HubPort.Target target() {
        return target;
    }

    @Override
    public double getCurrent(CurrentUnit unit) {
        return 0;
    }

    @Override
    public double getCurrentAlert(CurrentUnit unit) {
        return 0;
    }

    @Override
    public void setCurrentAlert(double current, CurrentUnit unit) {}

    @Override
    public boolean isOverCurrent() {
        return false;
    }

    @Override
    public MotorConfigurationType getMotorType() {
        return type != null ? type : MotorConfigurationType.getUnspecifiedMotorType();
    }

    @Override
    public void setMotorType(MotorConfigurationType motorType) {}

    @Override
    public DcMotorController getController() {
        return null;
    }

    @Override
    public int getPortNumber() {
        return 0;
    }

    @Override
    public void setZeroPowerBehavior(ZeroPowerBehavior zeroPowerBehavior) {
        this.zeroPowerBehavior = zeroPowerBehavior;
    }

    @Override
    public ZeroPowerBehavior getZeroPowerBehavior() {
        return zeroPowerBehavior;
    }

    @Override
    public void setPowerFloat() {}

    @Override
    public boolean getPowerFloat() {
        return false;
    }

    @Override
    public void setTargetPosition(int position) {
        target = new HubPort.Target(
                position, TargetTolerance.of(targetPositionTolerance).fold(tolerance -> tolerance, rule -> {
                    throw new IllegalArgumentException(rule);
                }));
        targetPosition = position;
        targetSent = true;
    }

    @Override
    public int getTargetPosition() {
        return targetPosition;
    }

    @Override
    public boolean isBusy() {
        return busy.getAsBoolean();
    }

    public void busyAsTheHubSays(BooleanSupplier hub) {
        busy = hub;
    }

    @Override
    public int getCurrentPosition() {
        return currentPosition;
    }

    @Override
    public void setMode(RunMode mode) {
        this.mode = mode;
        if (mode == RunMode.RUN_TO_POSITION && !targetSent) {
            throw new TargetPositionNotSetException();
        }
    }

    @Override
    public RunMode getMode() {
        return mode;
    }

    @Override
    public void setDirection(Direction direction) {
        this.direction = direction;
    }

    @Override
    public Direction getDirection() {
        return direction;
    }

    @Override
    public void setPower(double power) {
        this.power = power;
        velocityWrittenLast = false;
        powerSetBy.add(caller());
    }

    private static String caller() {
        return callerOutside(new Throwable().getStackTrace(), FakeDcMotorEx.class.getName());
    }

    static String callerOutside(StackTraceElement[] frames, String ownClassName) {
        for (StackTraceElement frame : frames) {
            if (!frame.getClassName().equals(ownClassName)) {
                return frame.getClassName();
            }
        }
        return "unknown";
    }

    @Override
    public double getPower() {
        return power;
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Unknown;
    }

    @Override
    public String getDeviceName() {
        return "fake motor";
    }

    @Override
    public String getConnectionInfo() {
        return "fake";
    }

    @Override
    public int getVersion() {
        return 0;
    }

    @Override
    public void resetDeviceConfigurationForOpMode() {}

    @Override
    public void close() {}
}
