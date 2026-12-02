package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.code.parts.Pusher;

@TeleOp(name = "Pusher Test", group = "Test")
public class PusherTest extends OpMode {
    private Pusher pollenPusher;
    public static double POLLEN_HOME_DEGREES = -100.0;
    public static double POLLEN_PUSH_DEGREES = -5.0;
    public static double NECTAR_HOME_DEGREES = 0.0;
    public static double NECTAR_PUSH_DEGREES = -40.0;
    private Pusher nectarPusher;
    public static double POLLEN_TRAVEL_MS = 500.0;
    public static double NECTAR_TRAVEL_MS = 200.0;
    public static double pollenServoPosition = POLLEN_HOME_DEGREES;
    public static double nectarServoPosition = NECTAR_HOME_DEGREES;

    @Override
    public void init() {
        pollenPusher = new Pusher(hardwareMap.get(Servo.class, "pollenPusher"), POLLEN_HOME_DEGREES, POLLEN_PUSH_DEGREES, POLLEN_TRAVEL_MS);
        nectarPusher = new Pusher(hardwareMap.get(Servo.class, "nectarPusher"), NECTAR_HOME_DEGREES, NECTAR_PUSH_DEGREES, NECTAR_TRAVEL_MS);
    }

    @Override
    public void loop() {
        pollenPusher.update(gamepad1.rightTriggerWasPressed());
        nectarPusher.update(gamepad1.leftTriggerWasPressed());

        if (gamepad1.yWasPressed()) {
            pollenServoPosition += 10.0;
            pollenPusher.setPosition(pollenServoPosition);
        } else if (gamepad1.aWasPressed()) {
            pollenServoPosition -= 10.0;
            pollenPusher.setPosition(pollenServoPosition);
        } else if (gamepad1.xWasPressed()) {
            nectarServoPosition -= 10.0;
            nectarPusher.setPosition(nectarServoPosition);
        } else if (gamepad1.bWasPressed()) {
            nectarServoPosition += 10.0;
            nectarPusher.setPosition(nectarServoPosition);
        }

        telemetry.addData("Pollen Position", pollenServoPosition);
        telemetry.addData("Pollen Pusher State", pollenPusher.getState());
        telemetry.addData("Nectar Position", nectarServoPosition);
        telemetry.addData("Nectar Pusher State", nectarPusher.getState());
        telemetry.update();
    }

    @Override
    public void stop() {
        pollenPusher.home();
    }
}