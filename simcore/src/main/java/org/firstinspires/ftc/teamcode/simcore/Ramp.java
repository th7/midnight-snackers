package org.firstinspires.ftc.teamcode.simcore;

public record Ramp(double degrees) {
    static final double LEAST_US = 500;

    static final double MOST_US = 2500;

    static final double STOWED_US = 600;

    static final double LEVEL_US = (LEAST_US + MOST_US) / 2;

    static final double DEGREES_PER_US = 270.0 / (MOST_US - LEAST_US);

    public static Ramp stowed() {
        return new Ramp(0);
    }

    public Ramp next(ServoSignal signal, double secondsPerSixtyDegrees, Seconds dt) {
        return slewedFrom(STOWED_US, signal, secondsPerSixtyDegrees, dt);
    }

    public Ramp slewedFromLevel(ServoSignal signal, double secondsPerSixtyDegrees, Seconds dt) {
        return slewedFrom(LEVEL_US, signal, secondsPerSixtyDegrees, dt);
    }

    public double askedFromLevel(ServoSignal signal) {
        if (!(signal instanceof ServoSignal.Pulse pulse)) {
            return degrees;
        }
        return asked(LEVEL_US, pulse);
    }

    public boolean up(double upDegrees) {
        return degrees >= upDegrees;
    }

    private Ramp slewedFrom(double zeroUs, ServoSignal signal, double secondsPerSixtyDegrees, Seconds dt) {
        if (!(signal instanceof ServoSignal.Pulse pulse)) {
            return this;
        }
        double target = asked(zeroUs, pulse);
        double most = 60 / secondsPerSixtyDegrees * dt.value();
        double toGo = target - degrees;
        return new Ramp(StrictMath.abs(toGo) <= most ? target : degrees + StrictMath.signum(toGo) * most);
    }

    private static double asked(double zeroUs, ServoSignal.Pulse pulse) {
        double heard = StrictMath.max(LEAST_US, StrictMath.min(MOST_US, pulse.microseconds()));
        return (heard - zeroUs) * DEGREES_PER_US;
    }
}
