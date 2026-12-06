package org.firstinspires.ftc.teamcode.simcore;

record Axis(double inertia, double lower, double upper) {
    record At(double place, double rate) {}

    At moved(At at, double pushed, double damping, double h) {
        double place;
        double rate;
        if (damping > 0) {
            double settling = damping / inertia;
            double settled = pushed / damping;
            double left = StrictMath.exp(-settling * h);
            rate = settled + (at.rate() - settled) * left;
            place = at.place() + settled * h + (at.rate() - settled) * (1 - left) / settling;
        } else {
            double accelerating = pushed / inertia;
            rate = at.rate() + accelerating * h;
            place = at.place() + at.rate() * h + accelerating * h * h / 2;
        }
        return within(new At(place, rate));
    }

    At within(At at) {
        if (at.place() >= upper) {
            return new At(upper, 0);
        }
        if (at.place() <= lower) {
            return new At(lower, 0);
        }
        return at;
    }

    HardStop stopAt(double place) {
        if (place <= lower) {
            return HardStop.LOWER;
        }
        if (place >= upper) {
            return HardStop.UPPER;
        }
        return HardStop.NONE;
    }

    static int substeps(Seconds dt, double longest, int most) {
        return (int) StrictMath.max(1, StrictMath.min(most, StrictMath.ceil(dt.value() / longest)));
    }
}
