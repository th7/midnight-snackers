package org.firstinspires.ftc.teamcode.simcore;

public record Stray(double torque, double speed, double mass) {
    public static Stray none() {
        return new Stray(1, 1, 1);
    }

    public static Drawn<Stray> drawn(Draws draws, double spread) {
        Drawn<Double> torque = Noise.strayed(draws, spread);
        Drawn<Double> speed = Noise.strayed(torque.next(), spread);
        Drawn<Double> mass = Noise.strayed(speed.next(), spread);
        return new Drawn<>(new Stray(torque.value(), speed.value(), mass.value()), mass.next());
    }

    public double torque(RevMotor motor, double volts, double motorRadiansPerSecond) {
        return torque * motor.stallNewtonMetres() * driven(motor, volts, motorRadiansPerSecond);
    }

    public double amps(RevMotor motor, double volts, double motorRadiansPerSecond) {
        return torque * motor.stallAmps() * driven(motor, volts, motorRadiansPerSecond);
    }

    public double damping(RevMotor motor) {
        return torque * motor.stallNewtonMetres() / (speed * motor.freeRadiansPerSecond());
    }

    private double driven(RevMotor motor, double volts, double motorRadiansPerSecond) {
        return volts / RevMotor.SHEET_VOLTS - motorRadiansPerSecond / (speed * motor.freeRadiansPerSecond());
    }
}
