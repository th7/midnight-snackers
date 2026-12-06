package org.firstinspires.ftc.teamcode.simcore;

public interface MechanismValue {
    String asked();

    String label();

    String unit();

    String says();

    double byDefault();

    double least();

    double most();

    default Checked<Double> admits(double value) {
        if (!(value >= least() && value <= most())) {
            return Checked.rejected(
                    label() + " is from " + least() + " to " + most() + " " + unit() + ", not " + value);
        }
        return Checked.ok(value + 0.0);
    }
}
