package org.firstinspires.ftc.teamcode.simcore;

record Fitting(double kSVolts, double kVVoltSecondsPerTick, double kAVoltSecondsSquaredPerTick) {
    static Fitting of(Feedforward fitted, Stray stray) {
        return new Fitting(
                fitted.kSVolts(),
                fitted.kVVoltSecondsPerTick() / stray.speed(),
                fitted.kAVoltSecondsSquaredPerTick() * stray.mass() / stray.torque());
    }

    Axis.At moved(Axis axis, Axis.At at, double ticksPerPlace, double falling, MotorDrive drive, double h) {
        Spin spun = new Spin(0, at.rate() * ticksPerPlace)
                .pushed(
                        kSVolts,
                        kVVoltSecondsPerTick,
                        kAVoltSecondsSquaredPerTick,
                        drive,
                        kAVoltSecondsSquaredPerTick * falling * ticksPerPlace,
                        h);
        return axis.within(
                new Axis.At(at.place() + spun.ticks() / ticksPerPlace, spun.ticksPerSecond() / ticksPerPlace));
    }

    double sped(double ticksPerSecond, MotorDrive drive, double h) {
        return new Spin(0, ticksPerSecond)
                .pushed(kSVolts, kVVoltSecondsPerTick, kAVoltSecondsSquaredPerTick, drive, 0, h)
                .ticksPerSecond();
    }

    double amps(RevMotor motor, MotorDrive drive, double ticksPerSecond, Stray stray) {
        if (drive instanceof MotorDrive.Driven driven) {
            return stray.torque()
                    * motor.stallAmps()
                    * (driven.volts() - kVVoltSecondsPerTick * ticksPerSecond)
                    / RevMotor.SHEET_VOLTS;
        }
        return 0;
    }
}
