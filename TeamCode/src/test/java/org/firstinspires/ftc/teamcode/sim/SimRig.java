package org.firstinspires.ftc.teamcode.sim;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Consumer;
import org.firstinspires.ftc.teamcode.fakes.FakeDashboard;
import org.firstinspires.ftc.teamcode.fakes.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.fakes.FakeImu;
import org.firstinspires.ftc.teamcode.fakes.FakeServoController;
import org.firstinspires.ftc.teamcode.fakes.FakeTouchSensor;
import org.firstinspires.ftc.teamcode.fakes.FakeVoltageSensor;
import org.firstinspires.ftc.teamcode.simcore.DeviceName;
import org.firstinspires.ftc.teamcode.simcore.HubPort;
import org.firstinspires.ftc.teamcode.simcore.LimitSwitches;
import org.firstinspires.ftc.teamcode.simcore.MechanismName;
import org.firstinspires.ftc.teamcode.simcore.MotorType;
import org.firstinspires.ftc.teamcode.simcore.Rig;
import org.firstinspires.ftc.teamcode.simcore.RigCondition;
import org.firstinspires.ftc.teamcode.simcore.RigConditions;
import org.firstinspires.ftc.teamcode.simcore.RigWorld;
import org.firstinspires.ftc.teamcode.simcore.RunMode;
import org.firstinspires.ftc.teamcode.simcore.Seconds;
import org.firstinspires.ftc.teamcode.simcore.Sense;
import org.firstinspires.ftc.teamcode.simcore.ServoSignal;
import org.firstinspires.ftc.teamcode.simcore.ZeroPower;

public final class SimRig implements SimWorld {
    private final Consumer<String> said;
    private final IdlingHardwareMap hardwareMap = new IdlingHardwareMap();
    private final Map<DeviceName, FakeDcMotorEx> motors = new LinkedHashMap<>();
    private final Map<DeviceName, MotorType> types = new HashMap<>();
    private final Map<DeviceName, FakeTouchSensor> switches = new HashMap<>();
    private final Map<MechanismName, FakeImu> imus = new HashMap<>();
    private final FakeServoController servoController = new FakeServoController();
    private final Map<DeviceName, Integer> servoPorts = new HashMap<>();
    private final FakeVoltageSensor battery;
    private final FakeDashboard dashboard = new FakeDashboard();
    private final List<String> idledSinceTheLastTick = new ArrayList<>();
    private final SimDriverStation.Placement.OnARig placed;
    private final String drawn;
    private RigWorld world;
    private long nanos = 0;

    public SimRig(SimDriverStation.Placement.OnARig placed, Consumer<String> said) {
        this.said = said;
        this.placed = placed;
        this.world = placed.seed() == null ? RigWorld.of(placed.rig()) : RigWorld.seeded(placed.rig(), placed.seed());
        this.drawn = drawn(placed, world);
        this.battery = new FakeVoltageSensor(world.volts());
        for (Rig.Mechanism mechanism : placed.rig().mechanisms()) {
            for (Rig.Motor turning : mechanism.motors()) {
                FakeDcMotorEx motor =
                        new FakeDcMotorEx(SimDevices.sdkType(turning.motor().configuredAs()));
                motors.put(turning.name(), motor);
                types.put(turning.name(), turning.motor().configuredAs());
                DeviceName name = turning.name();
                motor.busyAsTheHubSays(() -> world.reports(asked()).get(name).busy());
                hardwareMap.dcMotor.put(turning.name().name(), motor);
            }
            for (LimitSwitches.Switch each : mechanism.switches().each()) {
                FakeTouchSensor sensor = new FakeTouchSensor();
                switches.put(each.name(), sensor);
                hardwareMap.touchSensor.put(each.name().name(), sensor);
            }
            for (Rig.Device device : mechanism.devices()) {
                int port = servoPorts.size();
                if (device.kind() == Rig.DeviceKind.SERVO) {
                    servoPorts.put(device.name(), port);
                    hardwareMap.servo.put(device.name().name(), new ServoImplEx(servoController, port, null));
                } else if (device.kind() == Rig.DeviceKind.CONTINUOUS_SERVO) {
                    servoPorts.put(device.name(), port);
                    hardwareMap.crservo.put(
                            device.name().name(),
                            new CRServoImplEx(servoController, port, DcMotorSimple.Direction.FORWARD, null));
                }
            }
            if (mechanism instanceof Rig.DrivetrainMechanism drivetrain) {
                drivetrain.drivetrain().imu().ifPresent(sensor -> {
                    FakeImu imu = FakeImu.mounted(SimDevices.sdkMounting(sensor.mounting()));
                    imus.put(drivetrain.name(), imu);
                    hardwareMap.put(sensor.name().name(), imu);
                });
            }
        }
        hardwareMap.voltageSensor.put(placed.rig().conditions().voltageSensor().name(), battery);
        readTheSensors();
    }

    public String drawn() {
        return drawn;
    }

    private static String drawn(SimDriverStation.Placement.OnARig placed, RigWorld world) {
        RigConditions conditions = placed.rig().conditions();
        String battery = String.format(
                "battery %.2f V resistance %.2f ohm drain %.4f V/s",
                world.volts(),
                conditions.value(RigCondition.RESISTANCE_OHMS),
                conditions.value(RigCondition.DRAIN_VOLTS_PER_SECOND));
        if (placed.seed() == null) {
            return String.format(
                    "exact: %s; loop %.0f ms steady", battery, conditions.value(RigCondition.LOOP_SECONDS) * 1000);
        }
        StringBuilder strays = new StringBuilder();
        for (RigWorld.Strayed strayed : world.strays()) {
            strays.append(String.format(
                    " %s torque x%.3f speed x%.3f mass x%.3f;",
                    strayed.name().name(),
                    strayed.stray().torque(),
                    strayed.stray().speed(),
                    strayed.stray().mass()));
        }
        return String.format(
                "seed %d:%s %s; loop %.0f ms spread %.2f hiccups %.0f%% of %.0f to %.0f ms",
                placed.seed(),
                strays,
                battery,
                conditions.value(RigCondition.LOOP_SECONDS) * 1000,
                conditions.value(RigCondition.LOOP_SPREAD),
                conditions.value(RigCondition.HICCUP_CHANCE) * 100,
                conditions.value(RigCondition.SHORTEST_HICCUP_SECONDS) * 1000,
                conditions.value(RigCondition.LONGEST_HICCUP_SECONDS) * 1000);
    }

    @Override
    public void wire(com.qualcomm.robotcore.eventloop.opmode.OpMode opMode) {
        opMode.hardwareMap = hardwareMap;
        if (opMode instanceof org.firstinspires.ftc.framework.robot.OpMode framed) {
            framed.useHardware(SimDevices.hardwareOf(hardwareMap, dashboard, this::nanoTime));
        }
    }

    @Override
    public long nanoTime() {
        return nanos;
    }

    @Override
    public List<TelemetryPacket> packets() {
        return dashboard.packets;
    }

    @Override
    public double nextLoopSeconds() {
        return world.loop().value();
    }

    @Override
    public void step(double dtSeconds) {
        nanos += Math.round(dtSeconds * 1e9);
        world = world.step(asked(), heard(), Valid.value(Seconds.of(dtSeconds))).fold(next -> next, rule -> {
            throw new IllegalStateException(rule);
        });
        readTheSensors();
    }

    @Override
    public synchronized SimRecording.Tick.Builder tickAt(double seconds, String step, List<TelemetryPacket> packets) {
        List<String> idled = List.copyOf(idledSinceTheLastTick);
        idledSinceTheLastTick.clear();
        return SimRecording.Tick.at(seconds, new Pose2d(0, 0, 0), step, new double[0], packets)
                .onARig(world.readings(), idled);
    }

    @Override
    public String madeOn() {
        return "rig " + placed.name().name();
    }

    @Override
    public Optional<SimDriverStation.Placement.OnARig> rig() {
        return Optional.of(placed);
    }

    private Map<DeviceName, RigWorld.Asked> asked() {
        Map<DeviceName, RigWorld.Asked> asked = new HashMap<>();
        for (Map.Entry<DeviceName, FakeDcMotorEx> named : motors.entrySet()) {
            FakeDcMotorEx motor = named.getValue();
            asked.put(
                    named.getKey(),
                    new RigWorld.Asked(
                            new HubPort.Wrote(
                                    types.get(named.getKey()),
                                    motor.getDirection() == DcMotorSimple.Direction.REVERSE
                                            ? Sense.REVERSE
                                            : Sense.FORWARD,
                                    runMode(motor.getMode()),
                                    motor.written(),
                                    motor.target()),
                            zeroPower(motor.getZeroPowerBehavior())));
        }
        return asked;
    }

    private Map<DeviceName, ServoSignal> heard() {
        Map<DeviceName, ServoSignal> heard = new HashMap<>();
        for (Map.Entry<DeviceName, Integer> servo : servoPorts.entrySet()) {
            heard.put(servo.getKey(), servoController.signal(servo.getValue()));
        }
        return heard;
    }

    private void readTheSensors() {
        battery.voltage = world.volts();
        for (RigWorld.DrivetrainReading reading : world.drivetrains()) {
            FakeImu imu = imus.get(reading.name());
            if (imu != null) {
                imu.yawRadians = reading.headingRadians();
                imu.yawRateRadiansPerSecond = reading.radiansPerSecond();
            }
        }
        for (RigWorld.SwitchReading reading : world.switches()) {
            FakeTouchSensor sensor = switches.get(reading.name());
            if (sensor != null) {
                sensor.pressed = reading.pressed();
            }
        }
        Map<DeviceName, RigWorld.Reported> reports = world.reports(asked());
        for (Map.Entry<DeviceName, FakeDcMotorEx> named : motors.entrySet()) {
            RigWorld.Reported reported = reports.get(named.getKey());
            if (reported != null) {
                named.getValue().currentPosition = reported.encoder().position();
                named.getValue().measuredVelocity = reported.encoder().velocity();
            }
        }
    }

    private static RunMode runMode(DcMotor.RunMode mode) {
        return switch (mode) {
            case RUN_WITHOUT_ENCODER -> RunMode.RUN_WITHOUT_ENCODER;
            case RUN_USING_ENCODER -> RunMode.RUN_USING_ENCODER;
            case RUN_TO_POSITION -> RunMode.RUN_TO_POSITION;
            case STOP_AND_RESET_ENCODER -> RunMode.STOP_AND_RESET_ENCODER;
            default -> throw new IllegalStateException("the SDK named a run mode the simulator does not know: " + mode);
        };
    }

    private static ZeroPower zeroPower(DcMotor.ZeroPowerBehavior behavior) {
        if (behavior == DcMotor.ZeroPowerBehavior.BRAKE) {
            return ZeroPower.BRAKE;
        }
        if (behavior == DcMotor.ZeroPowerBehavior.FLOAT) {
            return ZeroPower.FLOAT;
        }
        return ZeroPower.UNKNOWN;
    }

    private synchronized void idled(Class<?> kind, String name) {
        String device = kind.getSimpleName() + " " + name;
        idledSinceTheLastTick.add(device);
        said.accept("Idle device: the rig has no " + kind.getSimpleName() + " named " + name
                + ", so it takes what is written to it and reads zero");
    }

    private final class IdlingHardwareMap extends HardwareMap {
        IdlingHardwareMap() {
            super(null, null);
            dcMotor = new Idling<>(DcMotor.class);
            servo = new Idling<>(Servo.class);
            crservo = new Idling<>(CRServo.class);
            analogInput = new Idling<>(AnalogInput.class);
            digitalChannel = new Idling<>(DigitalChannel.class);
            touchSensor = new Idling<>(TouchSensor.class);
            colorSensor = new Idling<>(ColorSensor.class);
            led = new Idling<>(LED.class);
        }

        @Override
        public <T> T tryGet(Class<? extends T> kind, String name) {
            synchronized (lock) {
                List<HardwareDevice> named = allDevicesMap.get(name.trim());
                if (named != null) {
                    for (HardwareDevice device : named) {
                        if (kind.isInstance(device)) {
                            return kind.cast(device);
                        }
                    }
                }
                HardwareDevice idle = idle(kind, name.trim());
                if (idle == null) {
                    return null;
                }
                put(name.trim(), idle);
                idled(kind, name.trim());
                return kind.cast(idle);
            }
        }

        private final class Idling<D extends HardwareDevice> extends DeviceMapping<D> {
            private final Class<D> kind;

            Idling(Class<D> kind) {
                super(kind);
                this.kind = kind;
            }

            @Override
            public D get(String name) {
                return IdlingHardwareMap.this.get(kind, name);
            }
        }
    }

    private static HardwareDevice idle(Class<?> kind, String name) {
        if (kind.isAssignableFrom(FakeDcMotorEx.class)) {
            return new FakeDcMotorEx();
        }
        if (kind.isAssignableFrom(FakeImu.class)) {
            return new FakeImu();
        }
        if (!kind.isInterface() || !HardwareDevice.class.isAssignableFrom(kind)) {
            return null;
        }
        String description = "idle " + kind.getSimpleName() + " " + name;
        return (HardwareDevice) Proxy.newProxyInstance(
                kind.getClassLoader(), new Class<?>[] {kind}, (proxy, method, args) -> {
                    if (method.getDeclaringClass() == Object.class) {
                        return objectMethod(proxy, method, args, description);
                    }
                    return nothing(method.getReturnType(), description);
                });
    }

    private static Object objectMethod(Object proxy, Method method, Object[] args, String description) {
        return switch (method.getName()) {
            case "equals" -> proxy == args[0];
            case "hashCode" -> System.identityHashCode(proxy);
            default -> description;
        };
    }

    private static Object nothing(Class<?> kind, String description) {
        if (kind == boolean.class) {
            return false;
        }
        if (kind == int.class) {
            return 0;
        }
        if (kind == long.class) {
            return 0L;
        }
        if (kind == double.class) {
            return 0.0;
        }
        if (kind == float.class) {
            return 0f;
        }
        if (kind == short.class) {
            return (short) 0;
        }
        if (kind == byte.class) {
            return (byte) 0;
        }
        if (kind == char.class) {
            return (char) 0;
        }
        if (kind == String.class) {
            return description;
        }
        if (kind.isEnum() && kind.getEnumConstants().length > 0) {
            return kind.getEnumConstants()[0];
        }
        return null;
    }
}
