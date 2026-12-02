package org.firstinspires.ftc.teamcode.code.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Pusher {
    public static double HOME_DEGREES = -100.0; //-65
    public static double PUSH_DEGREES = -5.0; //5
    public static double TRAVEL_MS = 500.0;
    public static double SHOT_COOLDOWN_MS = 150.0;

    private final Servo servo;
    private final double homeDegrees;
    private final double pushDegrees;
    private final double travelMs;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shotCooldownTimer = new ElapsedTime();

    private int state = 0;
    private boolean previousPressed = false;
    private boolean hasShot = false;

    public Pusher(Servo servo) {
        this(servo, HOME_DEGREES, PUSH_DEGREES, TRAVEL_MS);
    }

    public Pusher(Servo servo, double homeDegrees, double pushDegrees, double travelMs) {
        this.servo = servo;
        this.homeDegrees = homeDegrees;
        this.pushDegrees = pushDegrees;
        this.travelMs = travelMs;
        servo.setPosition(toServoPosition(homeDegrees));
    }

    public void update(boolean pressed) {
        if (state == 0 && pressed && !previousPressed
                && (!hasShot || shotCooldownTimer.milliseconds() >= SHOT_COOLDOWN_MS)) {
            servo.setPosition(toServoPosition(pushDegrees));
            timer.reset();
            shotCooldownTimer.reset();
            hasShot = true;
            state = 1;
        } else if (state == 1 && timer.milliseconds() >= travelMs) {
            servo.setPosition(toServoPosition(homeDegrees));
            timer.reset();
            state = 2;
        } else if (state == 2 && timer.milliseconds() >= travelMs) {
            state = 0;
        }

        previousPressed = pressed;
    }

    public int getState() {
        return state;
    }

    public void setPosition(double degrees) {
        servo.setPosition(toServoPosition(degrees));
    }

    public void home() {
        servo.setPosition(toServoPosition(homeDegrees));
        state = 0;
    }

    private static double toServoPosition(double degrees) {
        return (degrees + 150.0) / 300.0;
    }
}
