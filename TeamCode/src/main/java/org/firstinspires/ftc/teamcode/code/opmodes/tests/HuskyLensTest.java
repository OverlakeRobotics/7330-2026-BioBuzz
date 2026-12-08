package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.HuskyLensCamera;

@TeleOp(name = "HuskyLens Test", group = "Test")
public class HuskyLensTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        HuskyLensCamera camera = new HuskyLensCamera(hardwareMap, "huskylens");
        boolean connected = camera.isConnected();

        if (connected) {
            camera.start();
        }

        telemetry.addData("HuskyLens", connected ? "connected" : "not responding");
        telemetry.update();

        waitForStart();
        while (opModeIsActive()) {
            if (connected) {
                camera.update();
            }

            telemetry.addData("HuskyLens", connected ? "connected" : "not responding");
            telemetry.addData("visible AprilTags", camera.getTags().size());

            int tagNumber = 1;
            for (HuskyLensCamera.TagSighting tag : camera.getTags()) {
                telemetry.addData("tag " + tagNumber, "%s | x error %+d px",
                        tag.toString(), tag.xErrorPx());
                tagNumber++;
            }

            telemetry.update();
            idle();
        }
    }
}
