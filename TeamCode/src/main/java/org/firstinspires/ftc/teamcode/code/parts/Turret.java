package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@Config
public class Turret {
    public static double AIM_DIRECTION = 1;
    public static double AIM_DEADBAND_DEGREES = 1.0;
    public static double AIM_KP = 0.015;
    public static double maxAimPower = 0.4;
    public static double MIN_ANGLE_DEGREES = 0;
    public static double MAX_ANGLE_DEGREES = 180;
    public static double START_ANGLE_DEGREES = 100;
    public static double DEGREES_PER_SECOND_AT_FULL_POWER = 565;
    public static double LIMIT_MARGIN_DEGREES = 5;

    private final CRServo servo;
    private double estimatedAngleDegrees;
    private double lastServoPower;
    private long lastAngleUpdateNanos;

    public Turret(CRServo servo, DcMotorSimple.Direction direction) {
        this.servo = servo;
        servo.setDirection(direction);
        estimatedAngleDegrees = Range.clip(START_ANGLE_DEGREES, MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);
        lastAngleUpdateNanos = System.nanoTime();
        stop();
    }

    public void aimAtBearing(double bearingDegrees) {
        if (!Double.isFinite(bearingDegrees) || Math.abs(bearingDegrees) <= Math.max(0, AIM_DEADBAND_DEGREES)) {
            stop();
        } else {
            double powerLimit = Range.clip(maxAimPower, 0, 1);
            double direction = AIM_DIRECTION < 0 ? -1 : 1;
            setLimitedPower(Range.clip(bearingDegrees * AIM_KP * direction, -powerLimit, powerLimit));
        }
    }

    public double getEstimatedAngleDegrees() {
        updateAngleEstimate();
        return estimatedAngleDegrees;
    }

    public void stop() {
        setLimitedPower(0);
    }

    private void setLimitedPower(double requestedPower) {
        updateAngleEstimate();

        double margin = Math.max(0, Math.min(LIMIT_MARGIN_DEGREES, (MAX_ANGLE_DEGREES - MIN_ANGLE_DEGREES) / 2));
        double lowerSoftLimit = MIN_ANGLE_DEGREES + margin;
        double upperSoftLimit = MAX_ANGLE_DEGREES - margin;
        double power = Range.clip(requestedPower, -1, 1);

        if ((estimatedAngleDegrees <= lowerSoftLimit && power < 0) || (estimatedAngleDegrees >= upperSoftLimit && power > 0)) {
            power = 0;
        }

        lastServoPower = power;
        servo.setPower(-power);
    }

    private void updateAngleEstimate() {
        long now = System.nanoTime();
        double elapsedSeconds = (now - lastAngleUpdateNanos) / 1_000_000_000.0;
        lastAngleUpdateNanos = now;

        double degreesPerSecond = Math.max(0, DEGREES_PER_SECOND_AT_FULL_POWER);
        estimatedAngleDegrees += lastServoPower * degreesPerSecond * elapsedSeconds;
        estimatedAngleDegrees = Range.clip(estimatedAngleDegrees, MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);
    }

    public void rotate(double power) {
        setLimitedPower(-power);
    }
}
