package org.firstinspires.ftc.teamcode.simcore;

public sealed interface MotorDrive {
    static MotorDrive driven(double volts) {
        return new Driven(Double.isFinite(volts) ? volts : 0);
    }

    static MotorDrive coasting() {
        return new Coasting();
    }

    static MotorDrive of(Power power, ZeroPower zeroPower, double batteryVolts) {
        if (power.value() == 0 && zeroPower == ZeroPower.FLOAT) {
            return coasting();
        }
        return driven(power.value() * batteryVolts);
    }

    record Driven(double volts) implements MotorDrive {}

    record Coasting() implements MotorDrive {}
}
