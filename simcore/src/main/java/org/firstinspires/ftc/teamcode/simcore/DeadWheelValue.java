package org.firstinspires.ftc.teamcode.simcore;

public enum DeadWheelValue implements MechanismValue {
    PARALLEL_IN_PER_TICK(
            DeadWheelPlace.PARALLEL,
            "in_per_tick",
            "Inches per tick",
            "in",
            "How far the parallel wheel rolls for each tick its encoder counts.",
            0.0005433029,
            0.00001,
            0.1),
    PARALLEL_OFFSET(
            DeadWheelPlace.PARALLEL,
            "offset_m",
            "Offset from the centre",
            "m",
            "How far left of the centre the parallel wheel rolls, negative to the right.",
            -0.00635,
            -1,
            1),
    PERPENDICULAR_IN_PER_TICK(
            DeadWheelPlace.PERPENDICULAR,
            "in_per_tick",
            "Inches per tick",
            "in",
            "How far the perpendicular wheel rolls for each tick its encoder counts.",
            0.0005433029,
            0.00001,
            0.1),
    PERPENDICULAR_OFFSET(
            DeadWheelPlace.PERPENDICULAR,
            "offset_m",
            "Offset from the centre",
            "m",
            "How far forward of the centre the perpendicular wheel rolls, negative behind it.",
            -0.0889,
            -1,
            1);

    private final DeadWheelPlace place;
    private final String part;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    DeadWheelValue(
            DeadWheelPlace place,
            String part,
            String label,
            String unit,
            String says,
            double byDefault,
            double least,
            double most) {
        this.place = place;
        this.part = part;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    public static DeadWheelValue inPerTick(DeadWheelPlace place) {
        return place == DeadWheelPlace.PARALLEL ? PARALLEL_IN_PER_TICK : PERPENDICULAR_IN_PER_TICK;
    }

    public static DeadWheelValue offset(DeadWheelPlace place) {
        return place == DeadWheelPlace.PARALLEL ? PARALLEL_OFFSET : PERPENDICULAR_OFFSET;
    }

    public DeadWheelPlace place() {
        return place;
    }

    @Override
    public String asked() {
        return place.key(part);
    }

    @Override
    public String label() {
        return label;
    }

    @Override
    public String unit() {
        return unit;
    }

    @Override
    public String says() {
        return says;
    }

    @Override
    public double byDefault() {
        return byDefault;
    }

    @Override
    public double least() {
        return least;
    }

    @Override
    public double most() {
        return most;
    }
}
