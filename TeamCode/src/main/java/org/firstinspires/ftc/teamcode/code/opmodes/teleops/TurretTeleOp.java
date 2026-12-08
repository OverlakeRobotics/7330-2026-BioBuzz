package org.firstinspires.ftc.teamcode.code.opmodes.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;
import org.firstinspires.ftc.teamcode.components.Webcam;

@Config
@TeleOp(name = "Turret TeleOp", group = "TeleOp")
public class TurretTeleOp extends BaseTeleOp {
    public static double INTAKE_POWER = 0.5;
    public static double TRANSFER_POWER = 0.6;
    public static double FEEDER_POWER = 1;
    public static double SHOOTER_RPM = 5000;
    public static double TICKS_PER_SECOND_PER_RPM = 28.0 / 60.0;
    public static String WEBCAM_NAME = Webcam.DEFAULT_WEBCAM_NAME;
    public static boolean USE_CLUSTER_TARGET = true;
    public static String TARGET_CLUSTER_NAME = "RED_SCORING";
    public static int TARGET_TAG_ID = -1;

    private Motor intake;
    private Motor transfer;
    private Motor feeder;
    private Shooter shooter;
    private Turret turret;
    private Webcam camera;

    private boolean intakeEnabled;
    private boolean transferEnabled;
    private boolean feederEnabled;
    private boolean shooterEnabled;
    private Webcam.Target target;

    @Override
    public void init() {
        super.init();

        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Motor(hardwareMap.get(DcMotorEx.class, "transfer"), DcMotorEx.Direction.REVERSE);
        feeder = new Motor(hardwareMap.get(DcMotorEx.class, "feeder"));
        shooter = new Shooter(hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.REVERSE);

        camera = new Webcam(hardwareMap, WEBCAM_NAME);
        turret = new Turret(hardwareMap.get(CRServo.class, "turret"),
                DcMotorSimple.Direction.FORWARD);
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
        if (gamepad1.bWasPressed()) {
            shooterEnabled = !shooterEnabled;
        }

        intake.setMotorPower(intakeEnabled ? INTAKE_POWER : 0);
        transfer.setMotorPower(transferEnabled ? TRANSFER_POWER : 0);
        feeder.setMotorPower(feederEnabled ? FEEDER_POWER : 0);
        shooter.setShooterVelocity(shooterEnabled ? SHOOTER_RPM * TICKS_PER_SECOND_PER_RPM : 0);

        target = null;
        if (camera.isStreaming()) {
            target = USE_CLUSTER_TARGET ? camera.findCluster(TARGET_CLUSTER_NAME) : camera.findSingleTag(TARGET_TAG_ID);
        }
        if (target != null) {
            turret.aimAtBearing(target.bearingDegrees);
        } else {
            turret.stop();
        }

        super.loop();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addLine("A: intake | X: transfer | Y: feeder | B: shooter");
        telemetry.addData("intake", intakeEnabled ? "on" : "off");
        telemetry.addData("transfer", transferEnabled ? "on" : "off");
        telemetry.addData("feeder", feederEnabled ? "on" : "off");
        telemetry.addData("shooter", shooterEnabled ? "on" : "off");
        telemetry.addData("shooter RPM", "target %.0f | actual %.0f",
                shooterEnabled ? SHOOTER_RPM : 0,
                shooter.getShooterVelocity() / TICKS_PER_SECOND_PER_RPM);
        telemetry.addData("webcam", camera.getCameraState());
        telemetry.addData("target mode", USE_CLUSTER_TARGET ? "hive cluster" : "single tag");
        telemetry.addData("turret target", target == null ? "no matching AprilTag visible" : target.toString());
        telemetry.addData("turret angle estimate", "%.1f° (limits %.0f° to %.0f°)",
                turret.getEstimatedAngleDegrees(),
                Turret.MIN_ANGLE_DEGREES,
                Turret.MAX_ANGLE_DEGREES);
    }

    @Override
    public void stop() {
        if (intake != null) {
            intake.setMotorPower(0);
        }
        if (transfer != null) {
            transfer.setMotorPower(0);
        }
        if (feeder != null) {
            feeder.setMotorPower(0);
        }
        if (shooter != null) {
            shooter.setShooterVelocity(0);
        }
        if (turret != null) {
            turret.stop();
        }
        if (camera != null) {
            camera.close();
        }
        super.stop();
    }
}
