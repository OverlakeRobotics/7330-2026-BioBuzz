package org.firstinspires.ftc.teamcode.code.opmodes.teleops;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.teamcode.code.parts.Motor;
import org.firstinspires.ftc.teamcode.code.parts.Shooter;
import org.firstinspires.ftc.teamcode.code.parts.Turret;

@Config
@TeleOp(name = "Turret TeleOp", group = "TeleOp")
public class TurretTeleOp extends BaseTeleOp {
    private Motor intake;
    private Motor transfer;
    private Motor feeder;
    private Turret turret;
    private Shooter shooter;

    @Override
    public void init() {
        intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Motor(hardwareMap.get(DcMotorEx.class, "transfer"));
        feeder = new Motor(hardwareMap.get(DcMotorEx.class, "feeder"));
        shooter = new Shooter(hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.FORWARD);
        turret = new Turret(hardwareMap.get(CRServo.class, "turret"));

        super.init();
    }

    @Override
    public void loop() {


        super.loop();
    }

    @Override
    public void stop() {
        super.stop();
    }
}
