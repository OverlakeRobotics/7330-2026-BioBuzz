package org.firstinspires.ftc.teamcode.code.helpers;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.code.parts.Pusher;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.system.PathPlanAuto;

public abstract class BasePathPlannerAuto extends PathPlanAuto {
    private static final double SHOOTER_RPM = 3000.0;
    private static final double INTAKE_POWER = 0.5;
    private static final double PUSH_DELAY_SECONDS = 1.0;
    private static final int DEFAULT_SHOT_COUNT = 5;

    private Motor intake;
    private Shooter pollenShooter;
    private Pusher pollenPusher;

    private final ElapsedTime pushTimer = new ElapsedTime();
    private int shotsPushed;
    private int shotsToPush = DEFAULT_SHOT_COUNT;

    @Override
    protected final void setup() {
        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
        pollenShooter = new Shooter(hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.REVERSE);
        pollenPusher = new Pusher(hardwareMap.get(Servo.class, "pollenPusher"));
    }

    @Override
    protected final void tags() {
        stopTag("shoot")
                .start(value -> {
                    shotsPushed = 0;
                    shotsToPush = Math.max(1, (int) Math.round(value));
                    intake.setMotorPower(INTAKE_POWER);
                    pollenShooter.setShooterVelocity(SHOOTER_RPM * 28.0 / 60.0);
                    pushTimer.reset();
                })
                .loop(() -> {
                    boolean pollenPusherWasBusy = pollenPusher.getState() != 0;
                    pollenPusher.update(false);

                    if (pollenPusherWasBusy && pollenPusher.getState() == 0) {
                        pushTimer.reset();
                    }

                    if (shotsPushed < shotsToPush && pollenPusher.getState() == 0 && pushTimer.seconds() >= PUSH_DELAY_SECONDS) {
                        pollenPusher.update(true);
                        shotsPushed++;
                    }
                })
                .until(() -> shotsPushed >= shotsToPush && pollenPusher.getState() == 0)
                .end(() -> {
                    intake.setMotorPower(0);
                    pollenShooter.setShooterVelocity(0);
                    pollenPusher.home();
                });

        tag("reset", pollenPusher::home);
    }

    @Override
    protected final void finish() {
        intake.setMotorPower(0);
        pollenShooter.setShooterVelocity(0);
        pollenPusher.home();
    }
}
