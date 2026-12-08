package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;

@Config
@TeleOp(name="Shooter Test", group="Test")

public class ShooterTest extends BaseTeleOp {
    private BasicHolonomicDrivetrain driveTrain;
    public static double driveVelocity = 2800;

    private Shooter pollenShooter;

    public static double pollenShooterVelocity = 5000;
    public static double TICKS_PER_SEC = (double) 28 /60;

    public static double SHOOTER_P = 0.0;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 12.5;
    public static double SHOOTER_RPM_TOLERANCE = 100.0;
    public static double SHOOTER_STABLE_TIME_MS = 250.0;

    private boolean pollenWasAtTarget = false;
    private boolean pollenReady = false;
    private final ElapsedTime pollenAtTargetTimer = new ElapsedTime();
    private boolean spinUpTiming = false;
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double lastSpinUpTime = -1;

    private double appliedShooterP = Double.NaN;
    private double appliedShooterI = Double.NaN;
    private double appliedShooterD = Double.NaN;
    private double appliedShooterF = Double.NaN;

    private Motor intake;
    private Motor transfer;
    private Motor feeder;
    private boolean transferEnabled;
    private boolean shooterEnabled;
    public static double INTAKE_POWER = 0.5;
    public static double TRANSFER_POWER = 0.8;
    public static double FEEDER_POWER = 1;


    @Override
    public void init() {
        pollenShooter = new Shooter(hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.REVERSE);
        updateShooterPIDF();

        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Motor(hardwareMap.get(DcMotorEx.class, "transfer"), DcMotorEx.Direction.REVERSE);
        feeder = new Motor(hardwareMap.get(DcMotorEx.class, "feeder"));
        super.init();

    }

    @Override
    public void loop() {
        super.loop();
        updateShooterPIDF();

        if (gamepad1.aWasPressed()) {
            transferEnabled = !transferEnabled;
        }
        if (gamepad1.yWasPressed()) {
//            if (pollenShooterVelocity == 0) {
//                spinUpTiming = true;
//                spinUpTimer.reset();
//            }
            shooterEnabled = !shooterEnabled;
        } else if (gamepad1.leftBumperWasPressed()) {
            pollenShooterVelocity = Math.max(0, pollenShooterVelocity - 100 * TICKS_PER_SEC);
        } else if (gamepad1.rightBumperWasPressed()) {
            pollenShooterVelocity += 100 * TICKS_PER_SEC;
        }

        if (gamepad2.dpadUpWasPressed()) {
            SHOOTER_P += 0.1;
        } else if (gamepad2.dpadDownWasPressed()) {
            SHOOTER_P = Math.max(0, SHOOTER_P - 0.1);
        } else if (gamepad2.dpadRightWasPressed()) {
            SHOOTER_I += 0.1;
        } else if (gamepad2.dpadLeftWasPressed()) {
            SHOOTER_I = Math.max(0, SHOOTER_I - 0.1);
        } else if (gamepad2.yWasPressed()) {
            SHOOTER_D += 0.1;
        } else if (gamepad2.aWasPressed()) {
            SHOOTER_D = Math.max(0, SHOOTER_D - 0.1);
        } else if (gamepad2.bWasPressed()) {
            SHOOTER_F += 0.10;
        } else if (gamepad2.xWasPressed()) {
            SHOOTER_F = Math.max(0, SHOOTER_F - 0.1);
        }

        intake.setMotorPower(transferEnabled ? INTAKE_POWER : 0);
        transfer.setMotorPower(transferEnabled ? TRANSFER_POWER : 0);
        feeder.setMotorPower(transferEnabled ? FEEDER_POWER : 0);

        pollenShooter.setShooterVelocity(shooterEnabled ? pollenShooterVelocity : 0);
//
//        boolean pollenAtSpeed = isPollenAtTargetSpeed();
//        if (spinUpTiming && pollenAtSpeed) {
//            lastSpinUpTime = spinUpTimer.milliseconds();
//            spinUpTiming = false;
//        }
    }

    private boolean isPollenAtTargetSpeed() {
        boolean atTarget = pollenShooterVelocity > 0
                && Math.abs(pollenShooter.getShooterVelocity() - pollenShooterVelocity) * 60.0 / 28.0 <= SHOOTER_RPM_TOLERANCE;

        if (atTarget) {
            if (!pollenWasAtTarget) {
                pollenAtTargetTimer.reset();
            }
            pollenReady = pollenAtTargetTimer.milliseconds() >= SHOOTER_STABLE_TIME_MS;
        } else {
            pollenAtTargetTimer.reset();
            pollenReady = false;
        }
        pollenWasAtTarget = atTarget;
        return pollenReady;
    }

    private void updateShooterPIDF() {
        if (SHOOTER_P != appliedShooterP || SHOOTER_I != appliedShooterI || SHOOTER_D != appliedShooterD || SHOOTER_F != appliedShooterF) {
            pollenShooter.setShooterPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
            appliedShooterP = SHOOTER_P;
            appliedShooterI = SHOOTER_I;
            appliedShooterD = SHOOTER_D;
            appliedShooterF = SHOOTER_F;
        }
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("last speed up ms: ", lastSpinUpTime < 0 ? "--" : String.format("%.0f", lastSpinUpTime));
        telemetry.addData("PIDF", "P %.3f I %.3f D %.3f F %.3f", SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        telemetry.addLine("----pollen shooter----");
        telemetry.addData("target rpm: ", pollenShooterVelocity * 60 / 28);
        telemetry.addData("actual rpm: ", pollenShooter.getShooterVelocity() * 60 / 28);

    }

    @Override
    public void stop() {
        pollenShooterVelocity = 0;
        pollenShooter.setShooterVelocity(0);
    }
}
