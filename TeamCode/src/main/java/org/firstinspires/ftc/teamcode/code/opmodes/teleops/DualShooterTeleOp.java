package org.firstinspires.ftc.teamcode.code.opmodes.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.code.parts.Pusher;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;


@Config
@TeleOp(name="Dual Shooter TeleOp", group="TeleOp")

public class DualShooterTeleOp extends BaseTeleOp {
    private Shooter pollenShooter;
    private Shooter nectarShooter;
    private Pusher pollenPusher;
    private Pusher nectarPusher;
    private Motor intake;

    public static double pollenShooterVelocity = 0;
    public static double nectarShooterVelocity = 0;
    public static double TICKS_PER_SEC = (double) 28 /60;

    private double intakePower;
    private boolean pollenEnabled = false;
    private boolean reversePollenEnabled = false;
    private boolean nectarEnabled = false;
    private boolean intakeEnabled = false;
    private boolean intakeReverseEnabled = false;

    private static final double POLLEN_HOME_DEGREES = -100.0;
    private static final double POLLEN_PUSH_DEGREES = -5.0;
    private static final double NECTAR_HOME_DEGREES = 0.0;
    private static final double NECTAR_PUSH_DEGREES = -40.0;
    private static final double NECTAR_REVERSE_KICK_RPM = 900.0;
    private static final double NECTAR_REVERSE_KICK_MS = 1000.0;
    private static final double POLLEN_REVERSE_KICK_RPM = 900.0;
    private static final double POLLEN_REVERSE_KICK_MS = 1000.0;
    private static final double POLLEN_RPM = 3050.0;
    private static final double NECTAR_RPM = 4100.0;
    private static final double INTAKE_POWER = 0.5;
    private int pollenPusherTravelMS = 400;
    private int nectarPusherTravelMS = 200;

    private final double pollenP = 2.0;
    private final double pollenI = 0.0;
    private final double pollenD = 0.0;
    private final double pollenF = 12.45;

    private final double nectarP = 2.0;
    private final double nectarI = 0.0;
    private final double nectarD = 0.0;
    private final double nectarF = 12.25;


    @Override
    public void init() {
        super.init();
        pollenShooter = new Shooter(hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.REVERSE);
        nectarShooter = new Shooter(hardwareMap.get(DcMotorEx.class, "nectarShooter"), DcMotorEx.Direction.FORWARD);
        pollenShooter.setShooterPIDFCoefficients(pollenP, pollenI, pollenD, pollenF);
        nectarShooter.setShooterPIDFCoefficients(nectarP, nectarI, nectarD, nectarF);
        pollenPusher = new Pusher(hardwareMap.get(Servo.class, "pollenPusher"), POLLEN_HOME_DEGREES, POLLEN_PUSH_DEGREES, pollenPusherTravelMS);
        nectarPusher = new Pusher(hardwareMap.get(Servo.class, "nectarPusher"), NECTAR_HOME_DEGREES, NECTAR_PUSH_DEGREES, nectarPusherTravelMS);
        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
    }

    @Override
    public void loop() {
        boolean pollenTogglePressed = gamepad1.leftBumperWasPressed();
        boolean pollenReverseTogglePressed = gamepad1.dpadDownWasPressed();
        boolean pollenPusherPressed = gamepad1.leftTriggerWasPressed();
        boolean nectarTogglePressed = gamepad1.rightBumperWasPressed();
        boolean nectarPusherPressed = gamepad1.rightTriggerWasPressed();
        boolean intakeTogglePressed = gamepad1.bWasPressed();
        boolean intakeReverseTogglePressed = gamepad1.xWasPressed();

        if (pollenTogglePressed) {
            pollenEnabled = !pollenEnabled;
            reversePollenEnabled = false;
            pollenShooterVelocity = pollenEnabled ? POLLEN_RPM * TICKS_PER_SEC : 0;
        }
        if (pollenReverseTogglePressed) {
            reversePollenEnabled = !reversePollenEnabled;
            pollenEnabled = false;
            pollenShooterVelocity = reversePollenEnabled ? -500 * TICKS_PER_SEC : 0;
        }
        if (nectarTogglePressed) {
            nectarEnabled = !nectarEnabled;
            nectarShooterVelocity = nectarEnabled ? NECTAR_RPM * TICKS_PER_SEC : 0;
        }
        if (intakeTogglePressed) {
            intakeEnabled = !intakeEnabled;
            intakeReverseEnabled = false;
            intakePower = intakeEnabled ? INTAKE_POWER : 0;
        }
        if (intakeReverseTogglePressed) {
            intakeReverseEnabled = !intakeReverseEnabled;
            intakeEnabled = true;
            intakePower = intakeReverseEnabled ? -INTAKE_POWER : 0;
        }

        boolean pollenReady = pollenShooter.getShooterVelocity() >= (POLLEN_RPM - 150) * TICKS_PER_SEC;
        boolean nectarReadyForShot = nectarShooter.getShooterVelocity() >= (NECTAR_RPM - 150) * TICKS_PER_SEC;
        pollenPusher.update(pollenPusherPressed && pollenReady);
        nectarPusher.update(nectarPusherPressed && nectarReadyForShot);
        intake.setMotorPower(intakePower);

        nectarShooter.setShooterVelocityWithReverseKick(
                nectarEnabled ? nectarShooterVelocity : 0,
                -NECTAR_REVERSE_KICK_RPM * TICKS_PER_SEC,
                NECTAR_REVERSE_KICK_MS);
        pollenShooter.setShooterVelocityWithReverseKick(
                pollenEnabled || reversePollenEnabled ? pollenShooterVelocity : 0,
                -POLLEN_REVERSE_KICK_RPM * TICKS_PER_SEC,
                POLLEN_REVERSE_KICK_MS);

        super.loop();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addLine("pollen shooter: left bumper");
        telemetry.addLine("reverse pollen shooter: dpad down");
        telemetry.addLine("pollen pusher: left trigger");
        telemetry.addLine("nectar shooter: right bumper");
        telemetry.addLine("nectar pusher: right trigger");
        telemetry.addLine("intake: b");
        telemetry.addLine();
        telemetry.addData("intake:", intakeEnabled ? "on" : "off");
        telemetry.addLine("----pollen----");
        telemetry.addData("target rpm: ", pollenShooterVelocity * 60 / 28);
        telemetry.addData("actual rpm: ", pollenShooter.getShooterVelocity() * 60 / 28);
        telemetry.addLine("----nectar----");
        telemetry.addData("target rpm: ", nectarShooterVelocity * 60 / 28);
        telemetry.addData("actual rpm: ", nectarShooter.getShooterVelocity() * 60 / 28);
    }

    @Override
    public void stop() {
        pollenShooter.setShooterVelocity(0);
        nectarShooter.setShooterVelocity(0);
        intake.setMotorPower(0);
        pollenPusher.home();
        nectarPusher.home();

        super.stop();
    }

}
