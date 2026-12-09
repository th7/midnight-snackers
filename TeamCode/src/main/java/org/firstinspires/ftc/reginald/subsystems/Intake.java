package org.firstinspires.ftc.reginald.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.framework.hardware.Hardware;
import org.firstinspires.ftc.framework.plans.Step;
import org.firstinspires.ftc.framework.robot.Gamepads;
import org.firstinspires.ftc.framework.robot.SubSystem;

public class Intake extends SubSystem {
    public static final double RUNNING_POWER = 0.7;

    private final DcMotorEx intake;
    private boolean on = false;
 //   private boolean revOn = false;

    public Intake(Hardware hardware) {
        this.intake = hardware.motor("intake");
    }

    public void on() {
        on = true;
    }

    public void off() {
        on = false;
    }

    public boolean isOn() {
        return on;
    }

//    public void revOn(){revOn = true;}
//    public void revOff(){revOn = false;}

    public Step spin() {
        return new Step("spin the intake", this::on, () -> false);
    }

    private void driveTheMotor() {
        intake.setPower(on ? RUNNING_POWER : 0);
    }
   // private void revDriveTheMotor(){intake.setPower(revOn ? (RUNNING_POWER * -1): 0);}

    @Override
    public void teleOp(Gamepads gamepads) {
        if (gamepads.gamepad1.square) {
            on();
        } else {
            off();
        }
//        if (gamepads.gamepad1.x) {
//            revOn();
//        } else {
//            revOff();
//        }
    }

    @Override
    public void loop() {
        driveTheMotor();
        //revDriveTheMotor();
    }
}
