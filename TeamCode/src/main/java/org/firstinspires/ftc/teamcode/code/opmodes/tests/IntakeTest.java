package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

@Config
@TeleOp(name="Intake Test", group="Test")

public class IntakeTest extends BaseTeleOp {
    private BasicHolonomicDrivetrain driveTrain;
    public static double driveVelocity = 2800;

    private Motor intake;
    private Motor transfer;
    private Motor feeder;

    public static double INTAKE_POWER = 0.5;
    public static double TRANSFER_POWER = 1;
    public static double FEEDER_POWER = 1;

    private boolean intakeEnabled;
    private boolean transferEnabled;
    private boolean feederEnabled;


    @Override
    public void init() {
        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Motor(hardwareMap.get(DcMotorEx.class, "transfer"), DcMotorEx.Direction.REVERSE);
        feeder = new Motor(hardwareMap.get(DcMotorEx.class, "feeder"));
        super.init();
    }

    @Override
    public void loop() {

        if (gamepad1.aWasPressed()) {
            intakeEnabled = !intakeEnabled;
        }
        if (gamepad1.xWasPressed()) {
            transferEnabled = !transferEnabled;
        }
        if (gamepad1.yWasPressed()) {
            feederEnabled = !feederEnabled;
        }

        if (gamepad1.dpadUpWasPressed()) {
            TRANSFER_POWER += 0.1;
        }
        if (gamepad1.dpadDownWasPressed()) {
            TRANSFER_POWER -= 0.1;
        }
        if (gamepad1.dpadRightWasPressed()) {
            TRANSFER_POWER += 0.1;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            TRANSFER_POWER -= 0.1;
        }
        if (gamepad1.rightBumperWasPressed()) {
            TRANSFER_POWER += 0.1;
        }
        if (gamepad1.leftBumperWasPressed()) {
            TRANSFER_POWER -= 0.1;
        }

        intake.setMotorPower(intakeEnabled ? INTAKE_POWER : 0);
        transfer.setMotorPower(transferEnabled ? TRANSFER_POWER : 0);
        feeder.setMotorPower(feederEnabled ? FEEDER_POWER : 0);

        super.loop();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addLine("A/Bumper: intake | X/Up/Dn: transfer | Y/Lt/Rt: feeder");
        telemetry.addData("intake power", INTAKE_POWER);
        telemetry.addData("transfer power", TRANSFER_POWER);
        telemetry.addData("feeder power", FEEDER_POWER);

    }




    @Override
    public void stop() {
        intake.setMotorPower(0);
    }

}
