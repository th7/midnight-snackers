package org.firstinspires.ftc.teamcode.simcore;

public final class RigDeadWheel {
    private final DeadWheelPlace place;
    private final DeviceName port;
    private final double inPerTick;
    private final double offsetMetres;
    private final DeadWheelCount counts;

    private RigDeadWheel(
            DeadWheelPlace place, DeviceName port, double inPerTick, double offsetMetres, DeadWheelCount counts) {
        this.place = place;
        this.port = port;
        this.inPerTick = inPerTick;
        this.offsetMetres = offsetMetres;
        this.counts = counts;
    }

    public static Checked<RigDeadWheel> of(
            DeadWheelPlace place, DeviceName port, double inPerTick, double offsetMetres, DeadWheelCount counts) {
        return DeadWheelValue.inPerTick(place)
                .admits(inPerTick)
                .then(tick -> DeadWheelValue.offset(place)
                        .admits(offsetMetres)
                        .map(offset -> new RigDeadWheel(place, port, tick, offset, counts)));
    }

    public static RigDeadWheel byDefault(DeadWheelPlace place, DeviceName port) {
        return new RigDeadWheel(
                place,
                port,
                DeadWheelValue.inPerTick(place).byDefault(),
                DeadWheelValue.offset(place).byDefault(),
                DeadWheelCount.COUNTS_DOWN);
    }

    public DeadWheelPlace place() {
        return place;
    }

    public DeviceName port() {
        return port;
    }

    public double inPerTick() {
        return inPerTick;
    }

    public double offsetMetres() {
        return offsetMetres;
    }

    public DeadWheelCount counts() {
        return counts;
    }

    public double value(DeadWheelValue value) {
        return value == DeadWheelValue.offset(place) ? offsetMetres : inPerTick;
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof RigDeadWheel that
                && place == that.place
                && port.equals(that.port)
                && Double.compare(inPerTick, that.inPerTick) == 0
                && Double.compare(offsetMetres, that.offsetMetres) == 0
                && counts == that.counts;
    }

    @Override
    public int hashCode() {
        return (place.hashCode() * 31 + port.hashCode()) * 31 + counts.hashCode();
    }

    @Override
    public String toString() {
        return place.label() + " on " + port + ", " + inPerTick + " in a tick, " + offsetMetres + " m off the center, "
                + counts.asked();
    }
}
