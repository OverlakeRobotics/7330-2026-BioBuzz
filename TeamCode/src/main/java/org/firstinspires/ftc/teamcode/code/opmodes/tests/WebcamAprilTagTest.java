package org.firstinspires.ftc.teamcode.code.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.Webcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

@Config
@TeleOp(name = "Webcam AprilTag Test", group = "Test")
public class WebcamAprilTagTest extends LinearOpMode {
    public static String WEBCAM_NAME = Webcam.DEFAULT_WEBCAM_NAME;

    @Override
    public void runOpMode() {
        Webcam camera = new Webcam(hardwareMap, WEBCAM_NAME);
        camera.enableDriverStationPreview();

        telemetry.addLine("AprilTag camera initializing");
        telemetry.addData("webcam", WEBCAM_NAME);
        telemetry.addLine("Driver Hub: INIT > menu > Camera Stream");
        telemetry.update();

        waitForStart();
        while (opModeIsActive()) {
            telemetry.addData("camera", camera.getCameraState());

            int count = 0;
            for (AprilTagDetection detection : camera.getDetections()) {
                count++;
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                    String name = cluster.metadata == null ? "unknown cluster" : cluster.metadata.name;

                    if (detection.ftcPose != null) {
                        telemetry.addData("cluster " + count, "%s | %d%% found | bearing %.1f° | range %.1f in",
                                name, cluster.percentClusterFound, detection.ftcPose.bearing, detection.ftcPose.range);
                    } else {
                        telemetry.addData("cluster " + count, "%s | pose unavailable", name);
                    }
                } else if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                    String name = single.metadata == null
                            ? "unknown" : single.metadata.name;
                    if (detection.ftcPose != null) {
                        telemetry.addData("tag " + count, "ID %d %s | bearing %.1f° | range %.1f in",
                                single.id, name, detection.ftcPose.bearing, detection.ftcPose.range);
                    } else {
                        telemetry.addData("tag " + count, "ID %d %s | pose unavailable", single.id, name);
                    }
                }
            }

            telemetry.addData("detections", count);
            telemetry.update();
            sleep(20);
        }

        camera.close();
    }
}
