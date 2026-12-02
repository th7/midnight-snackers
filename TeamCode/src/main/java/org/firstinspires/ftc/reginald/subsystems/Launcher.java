package org.firstinspires.ftc.reginald.subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.framework.hardware.Dashboard;
import org.firstinspires.ftc.framework.hardware.Hardware;
import org.firstinspires.ftc.framework.robot.Gamepads;
import org.firstinspires.ftc.framework.robot.Prints;
import org.firstinspires.ftc.framework.robot.SubSystem;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Launcher extends SubSystem {
    private final DcMotorEx flywheelFront;
    private final DcMotorEx flywheelBack;

    private double ticksPerRev;

    private final Dashboard telemetry;
    private static final PIDFCoefficients GAINS = new PIDFCoefficients(10.0, 0,0,11.7);
    public Launcher(Hardware hardware, Dashboard telemetry){
        this.flywheelFront = hardware.motor("flywheelFront");
        this.flywheelBack = hardware.motor("flywheelBack");
        this.telemetry = telemetry;
    }
    @Override
    public void init(){
        flywheelFront.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelBack.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelFront.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, GAINS);
        flywheelBack.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, GAINS);
        //ticksPerRev = flywheelBack.getMotorType().getTicksPerRev();
        ticksPerRev = 28.0;
    }

    @Override
    public void loop(){
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("TicksPerRev", ticksPerRev);
        telemetry.send(packet);
    }

    private void setFrontRpm(double frontRpm){
        flywheelFront.setVelocity(frontRpm * ticksPerRev / 60.0);
    }

    private void setBackRpm(double backRpm){
        flywheelBack.setVelocity(backRpm * ticksPerRev / 60.0);
    }


    @Override
    public void teleOp(Gamepads gamepads) {
        if (gamepads.gamepad1.right_bumper) {
            setBackRpm(2000);
            setFrontRpm(1000);
        } else {
            setBackRpm(0);
            setFrontRpm(0);
        }
    }
}
