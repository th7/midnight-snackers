package org.firstinspires.ftc.reginald.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.framework.hardware.Hardware;
import org.firstinspires.ftc.framework.robot.Gamepads;
import org.firstinspires.ftc.framework.robot.SubSystem;

public class Feeder extends SubSystem {

    public static final double RUN_POWER = 1;
    private final CRServo feeder;
    private final CRServo feeder1;
    private boolean on = false;
    private boolean off = false;
    public Feeder(Hardware hardware) {
        this.feeder = hardware.crservo("ContServo");
        this.feeder1 = hardware.crservo("ContServo1");
    }

    public void on() {
        on = true;
    }

    public void off() {
        on = false;
    }

    private void driveTheServo() {
        feeder.setPower(on ? RUN_POWER : 0);
        feeder1.setPower(on ? RUN_POWER: 0);
    }

    @Override
    public void teleOp(Gamepads gamepads) {
        if(gamepads.gamepad1.circle){
            on();
        } else {
            off();
        }
    }
    @Override
    public void init(){
        feeder.setDirection(CRServo.Direction.REVERSE);
        feeder1.setDirection(CRServo.Direction.REVERSE);
    }
    @Override
    public void loop(){
        driveTheServo();
    }
}
