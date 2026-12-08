package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

public class Webcam implements AutoCloseable {
    public static final String DEFAULT_WEBCAM_NAME = "Webcam 1";

    public static class Target {
        public final String name;
        public final int id;
        public final boolean isCluster;
        public final int percentClusterFound;
        public final double bearingDegrees;
        public final double rangeInches;
        public final double yawDegrees;

        private Target(String name, int id, boolean isCluster, int percentClusterFound,
                       double bearingDegrees, double rangeInches, double yawDegrees) {
            this.name = name;
            this.id = id;
            this.isCluster = isCluster;
            this.percentClusterFound = percentClusterFound;
            this.bearingDegrees = bearingDegrees;
            this.rangeInches = rangeInches;
            this.yawDegrees = yawDegrees;
        }

        @Override
        public String toString() {
            if (isCluster) {
                return String.format(Locale.US, "%s cluster (%d%% found), bearing %.1f°",
                        name, percentClusterFound, bearingDegrees);
            }
            return String.format(Locale.US, "%s (ID %d), bearing %.1f°",
                    name, id, bearingDegrees);
        }
    }

    private final AprilTagProcessor processor;
    private final VisionPortal portal;

    public Webcam(HardwareMap hardwareMap) {
        this(hardwareMap, DEFAULT_WEBCAM_NAME);
    }

    public Webcam(HardwareMap hardwareMap, String webcamName) {
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .build();
        processor.setDecimation(2);

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .addProcessor(processor)
                .build();
    }

    public VisionPortal.CameraState getCameraState() {
        return portal.getCameraState();
    }

    public boolean isStreaming() {
        return getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public void enableDriverStationPreview() {
        CameraStreamServer.getInstance().setSource(portal);
    }

    public List<AprilTagDetection> getDetections() {
        return processor.getDetections();
    }

    public Target findCluster(String clusterName) {
        String wanted = normalizeName(clusterName);
        for (AprilTagDetection detection : getDetections()) {
            if (!(detection instanceof AprilTagClusterDetection)
                    || detection.ftcPose == null) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null) {
                continue;
            }

            if (wanted.isEmpty()
                    || wanted.equals(normalizeName(cluster.metadata.shortName))
                    || wanted.equals(normalizeName(cluster.metadata.name))) {
                return new Target(cluster.metadata.name, -1, true,
                        cluster.percentClusterFound, detection.ftcPose.bearing,
                        detection.ftcPose.range, detection.ftcPose.yaw);
            }
        }
        return null;
    }

    public Target findSingleTag(int tagId) {
        for (AprilTagDetection detection : getDetections()) {
            if (!(detection instanceof AprilTagSingleDetection)
                    || detection.ftcPose == null) {
                continue;
            }

            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (single.metadata != null && (tagId < 0 || single.id == tagId)) {
                return new Target(single.metadata.name, single.id, false, 100,
                        detection.ftcPose.bearing, detection.ftcPose.range,
                        detection.ftcPose.yaw);
            }
        }
        return null;
    }

    @Override
    public void close() {
        portal.close();
    }

    private static String normalizeName(String name) {
        return name == null ? "" : name.replace(' ', '_').toUpperCase(Locale.US);
    }
}
