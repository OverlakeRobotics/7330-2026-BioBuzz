package org.firstinspires.ftc.teamcode.code.parts;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Shooter {
    public final double MAX_VELOCITY = 2800;
    private final DcMotorEx shooterMotor;
    private final ElapsedTime reverseKickTimer = new ElapsedTime();
    private double lastRequestedVelocity = 0;
    private boolean reverseKickActive = false;

    public Shooter(DcMotorEx shooterMotor, DcMotorEx.Direction direction) {
        this.shooterMotor = shooterMotor;

        this.shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.shooterMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        this.shooterMotor.setDirection(direction);
    }

    public void setShooterVelocity(double velocity) {
        reverseKickActive = false;
        lastRequestedVelocity = velocity;
        applyShooterVelocity(velocity);
    }

    private void applyShooterVelocity(double velocity) {
        double clamped = Range.clip(velocity, -MAX_VELOCITY, MAX_VELOCITY);
        this.shooterMotor.setVelocity(clamped);
    }

    public void setShooterVelocityWithReverseKick(double targetVelocity, double reverseKickVelocity, double kickDurationMs) {
        if (targetVelocity <= 0) {
            reverseKickActive = false;
            lastRequestedVelocity = targetVelocity;
            applyShooterVelocity(targetVelocity);
            return;
        }

        if (lastRequestedVelocity <= 0) {
            reverseKickTimer.reset();
            reverseKickActive = true;
        }
        lastRequestedVelocity = targetVelocity;

        if (reverseKickActive && reverseKickTimer.milliseconds() < kickDurationMs) {
            applyShooterVelocity(reverseKickVelocity);
        } else {
            reverseKickActive = false;
            applyShooterVelocity(targetVelocity);
        }
    }

    public void setShooterPIDFCoefficients(double p, double i, double d, double f) {
        shooterMotor.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public double getShooterVelocity() {
        return shooterMotor.getVelocity();
    }

    public void setShooterPower(double power) {
        double clamped = Range.clip(power, -1.0, 1.0);
        this.shooterMotor.setPower(clamped);
    }

    public double getShooterPower() {
        return shooterMotor.getPower();
    }

    public double getCurrentPosition() {
        return shooterMotor.getCurrentPosition();
    }
}
