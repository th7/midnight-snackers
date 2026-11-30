package org.firstinspires.ftc.teamcode.simcore;

public final class RobotDescription {
    private static final double AN_INCH = 1;

    private final Configuration configuration;
    private final HubMounting hub;
    private final Constants constants;
    private final Directions directions;

    private RobotDescription(Configuration configuration, HubMounting hub, Constants constants, Directions directions) {
        this.configuration = configuration;
        this.hub = hub;
        this.constants = constants;
        this.directions = directions;
    }

    public static RobotDescription reginalds() {
        return new RobotDescription(
                Configuration.reginalds(), HubMounting.reginalds(), Constants.defaults(), Directions.reginalds());
    }

    public static RobotDescription of(
            Configuration configuration, HubMounting hub, Constants constants, Directions directions) {
        return new RobotDescription(configuration, hub, constants, directions);
    }

    public RobotDescription with(Constants constants) {
        return new RobotDescription(configuration, hub, constants, directions);
    }

    public RobotDescription with(Directions directions) {
        return new RobotDescription(configuration, hub, constants, directions);
    }

    public Configuration configuration() {
        return configuration;
    }

    public HubMounting hub() {
        return hub;
    }

    public Constants constants() {
        return constants;
    }

    public Directions directions() {
        return directions;
    }

    public boolean hubAsBuilt() {
        return hub.equals(HubMounting.reginalds());
    }

    public boolean configurationAsBuilt() {
        return configuration.equals(Configuration.reginalds());
    }

    public boolean directionsAsBuilt() {
        return directions.asBuilt();
    }

    public boolean driveMotorsAsBuilt() {
        for (Wheel wheel : Wheel.values()) {
            if (directions.reversed(wheel.mechanism())) {
                return false;
            }
        }
        return true;
    }

    public boolean spindexerAsBuilt() {
        if (directions.reversed(Mechanism.SPINNER)) {
            return false;
        }
        for (Constant changed : constants.changed().keySet()) {
            if (changed.group() == Constant.Group.SPINDEXER) {
                return false;
            }
        }
        return true;
    }

    public boolean launcherAsBuilt() {
        for (Flywheels.Side side : Flywheels.Side.values()) {
            if (directions.reversed(side.mechanism())) {
                return false;
            }
        }
        for (Constant changed : constants.changed().keySet()) {
            if (changed.group() == Constant.Group.LAUNCHER) {
                return false;
            }
        }
        return true;
    }

    public boolean launchAsBuilt() {
        for (Constant changed : constants.changed().keySet()) {
            if (changed.group() == Constant.Group.LAUNCH) {
                return false;
            }
        }
        return true;
    }

    public Checked<Launch> launch() {
        return flywheels()
                .map(wheels -> new Launch(
                        wheels,
                        new Vec3(
                                constants.value(Constant.LAUNCHER_FORWARD_IN),
                                constants.value(Constant.LAUNCHER_LEFT_IN),
                                constants.value(Constant.LAUNCHER_HEIGHT_IN)),
                        constants.value(Constant.LAUNCHER_PITCH_DEGREES),
                        constants.value(Constant.LAUNCHER_ROLL_DEGREES)));
    }

    public Checked<Flywheels> flywheels() {
        return Feedforward.of(
                        constants.value(Constant.FLYWHEEL_FRONT_KS_VOLTS),
                        constants.value(Constant.FLYWHEEL_FRONT_KV_VOLT_SECONDS_PER_TICK),
                        constants.value(Constant.FLYWHEEL_FRONT_KA_VOLT_SECONDS_SQUARED_PER_TICK))
                .then(front -> Feedforward.of(
                                constants.value(Constant.FLYWHEEL_BACK_KS_VOLTS),
                                constants.value(Constant.FLYWHEEL_BACK_KV_VOLT_SECONDS_PER_TICK),
                                constants.value(Constant.FLYWHEEL_BACK_KA_VOLT_SECONDS_SQUARED_PER_TICK))
                        .then(back -> Flywheel.TicksPerTurn.of(constants.value(Constant.FLYWHEEL_TICKS_PER_TURN))
                                .then(ticks -> Flywheels.of(
                                        front,
                                        back,
                                        ticks,
                                        constants.value(Constant.FLYWHEEL_FRONT_DIAMETER_IN),
                                        constants.value(Constant.FLYWHEEL_BACK_DIAMETER_IN),
                                        constants.value(Constant.FLYWHEEL_SAG_VOLTS_PER_VOLT)))));
    }

    public boolean asBuilt() {
        return hubAsBuilt() && configurationAsBuilt() && constants.asBuilt() && directionsAsBuilt();
    }

    public Checked<DeadWheels> deadWheels() {
        return DeadWheels.at(
                constants.value(Constant.DEAD_WHEEL_IN_PER_TICK),
                constants.value(Constant.PARALLEL_DEAD_WHEEL_Y_IN),
                constants.value(Constant.PERPENDICULAR_DEAD_WHEEL_X_IN),
                counting(Mechanism.PARALLEL_DEAD_WHEEL),
                counting(Mechanism.PERPENDICULAR_DEAD_WHEEL));
    }

    private Sense counting(Mechanism deadWheel) {
        return directions.reversed(deadWheel) ? Sense.FORWARD : Sense.REVERSE;
    }

    public Checked<Drivetrain> drivetrain(PerWheel<Noise.Motor> noise) {
        return Feedforward.of(
                        constants.value(Constant.DRIVE_KS_VOLTS),
                        constants.value(Constant.DRIVE_KV_VOLT_SECONDS_PER_IN),
                        constants.value(Constant.DRIVE_KA_VOLT_SECONDS_SQUARED_PER_IN))
                .then(perInch ->
                        Drivetrain.of(perInch, AN_INCH, noise, PerWheel.each(wheel -> wheel.drives(directions))));
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof RobotDescription that
                && configuration.equals(that.configuration)
                && hub.equals(that.hub)
                && constants.equals(that.constants)
                && directions.equals(that.directions);
    }

    @Override
    public int hashCode() {
        return 31 * (31 * (31 * configuration.hashCode() + hub.hashCode()) + constants.hashCode())
                + directions.hashCode();
    }
}
