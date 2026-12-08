package org.firstinspires.ftc.teamcode.code.parts;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// use for intake, transfer, and feeder
public class Motor {
    private final DcMotorEx motor;

    public Motor(DcMotorEx motor) {
        this.motor = motor;

        this.motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        this.motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        this.motor.setDirection(DcMotorEx.Direction.FORWARD);
    }

    public Motor(DcMotorEx motor, DcMotorEx.Direction direction) {
        this.motor = motor;

        this.motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        this.motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        this.motor.setDirection(direction);
    }

    public void setMotorPower(double power) {
        power = Math.max(-1.0, Math.min(1.0, power));
        motor.setPower(power);
    }
}