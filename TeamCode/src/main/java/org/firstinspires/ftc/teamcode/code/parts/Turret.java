package org.firstinspires.ftc.teamcode.code.parts;

import com.qualcomm.robotcore.hardware.CRServo;

public class Turret {
    private final CRServo servo;

    public Turret(CRServo servo) {
        this.servo = servo;
    }
}
