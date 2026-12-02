package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

@Config
public abstract class BaseTeleOp extends OpMode {
    protected OdometryHolonomicDrivetrain driveTrain;
    public static double driveVelocity = 2800;
    protected Pose2D startPosition =
            new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);

    @Override
    public void init() {
        driveTrain = new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                new GoBildaPinpointOdometry(
                        hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"))
        );

        Pose2D autoEndPosition = AutoPoseHandoff.consume();
        driveTrain.setPosition(autoEndPosition != null ? autoEndPosition : startPosition);
    }

    @Override
    public void loop() {
        driveTrain.updatePosition();
        driveTrain.setVelocityDrive(
                -gamepad1.left_stick_y * driveVelocity,
                -gamepad1.left_stick_x * driveVelocity,
                -gamepad1.right_stick_x * driveVelocity);
        driveTrain.drive();

        addTelemetry();
        telemetry.update();
    }

    protected void addTelemetry() {

    }

    @Override
    public void stop() {
        if (driveTrain != null) {
            driveTrain.stop();
        }
    }
}
