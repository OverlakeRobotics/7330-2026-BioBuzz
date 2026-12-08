package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Turret;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends BaseTeleOp {
    private Turret turret;
    private double power = 0.4;

    @Override
    public void init() {
        super.init();

        turret = new Turret(hardwareMap.get(CRServo.class, "turret"), DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void loop() {
        if (gamepad1.rightBumperWasPressed()) {
            power += 0.2;
        }
        if (gamepad1.leftBumperWasPressed()) {
            power -= 0.2;
        }
        power = Math.max(0, Math.min(1, power));
        if (gamepad1.x) {
            turret.rotate(-power);
        } else if (gamepad1.b) {
            turret.rotate(power);
        } else {
            turret.rotate(0);
        }
        super.loop();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("turret angle estimate", "%.1f° (limits %.0f° to %.0f°)",
                turret.getEstimatedAngleDegrees(), Turret.MIN_ANGLE_DEGREES, Turret.MAX_ANGLE_DEGREES);
        telemetry.addData("power", "%.2f | hold X left, B right; bumpers adjust", power);
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.stop();
        }
        super.stop();
    }
}
