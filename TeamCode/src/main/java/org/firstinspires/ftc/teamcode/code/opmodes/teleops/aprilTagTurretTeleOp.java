package org.firstinspires.ftc.teamcode.code.opmodes.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.helpers.BaseTeleOp;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection; // verify package in your SDK 12 copy
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 *   Left stick ... drive (BaseTeleOp)
 *   Bumpers ...... turn the robot: right bumper clockwise, left bumper counter-clockwise (BUMPER_ROTATE_POWER).
 *                  BaseTeleOp turns with the right stick, which is now the turret jog, so the bumpers stand in for it.
 *   Right stick X  manual turret jog (stick right = clockwise); overrides auto-aim while held
 *   A ............ toggle auto-aim
 *   B ............ toggle flywheel
 *   X ............ toggle the feeder WITH checks: it runs only while the flywheel is at speed and, with auto-aim on,
 *                  the turret is on a CAMERA-confirmed target. It pauses by itself whenever a check fails.
 *   Y ............ toggle intake AND transfer
 *   Right trigger  toggle FORCE feed (feeds with no checks)
 *   Left trigger . unjam: reverse intake, transfer and feeder while held
 *   D-pad up/down  flywheel velocity +/- SHOOTER_VELOCITY_STEP
 *   D-pad right .. tell the code the turret is facing forward (see "Turret setup")
 */
@Config
@TeleOp(name = "AprilTag TeleOp", group = "TeleOp")
public class aprilTagTurretTeleOp extends BaseTeleOp {

    // ---------------------------------------------------------------- odometry start and field layout
    /**
     * Starting pose used when no autonomous pose is handed over (BaseTeleOp prefers AutoPoseHandoff, which
     * must then be in the same field frame). Top-left corner: -72 + half the robot's width, in both axes.
     */
    public static double START_X_IN = -63;
    public static double START_Y_IN = -63;
    /** ASSUMPTION: 0 = facing +X (toward the audience, "down" in a diagram), 90 = facing the blue wall. */
    public static double START_HEADING_DEG = 0;
    /**
     * ASSUMPTION, approximate: where to aim before the camera has seen the red hive. The hive structure is at the
     * field center and the two hives sit side by side, so the red one is a little toward the red wall (-Y).
     * The 12.75 comes from other teams' reading of the field CAD, not from the manual. Measure it.
     */
    public static double RED_HIVE_X_IN = 0;
    public static double RED_HIVE_Y_IN = -12.75;

    // ---------------------------------------------------------------- camera
    /** ASSUMPTION: hardware-map name of the webcam, which is mounted on the turret. */
    public static String CAMERA_NAME = "Webcam 1";
    /** A sighting this recent counts as "camera-confirmed". */
    public static double VISION_FRESH_S = 0.5;
    /** After this long without a sighting, fall back to the coarse field-layout guess. */
    public static double MEMORY_TIMEOUT_S = 20.0;

    // ---------------------------------------------------------------- turret (angles: degrees from robot forward, CCW positive)
    /** ASSUMPTION: flip if positive power turns the turret clockwise instead of counter-clockwise. */
    private static final DcMotorSimple.Direction TURRET_SERVO_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** Travel is +/- this many degrees from forward (270 total). */
    public static double TURRET_LIMIT_DEG = 135;
    /** The turret is never driven closer than this to a limit. */
    public static double TURRET_LIMIT_MARGIN_DEG = 5;
    /** Angle the turret is physically at when the OpMode starts and after Back + Y: facing forward. */
    public static double TURRET_START_DEG = 0;
    /** ASSUMPTION, must be calibrated: turret speed at power 1.0, in degrees per second. Includes the 1:2.2 gearing. */
    public static double TURRET_DEG_PER_SEC_AT_FULL_POWER = 300;
    /** ASSUMPTION: servo power per degree of error. */
    public static double TURRET_KP = 0.02;
    public static double TURRET_DEADBAND_DEG = 2.0;
    public static double TURRET_MAX_POWER = 0.5;
    /**
     * Feed-forward: how much of the target's apparent turning rate (from the robot rotating or driving) is added
     * to the servo power. 1.0 cancels the lag a pure P loop has while the robot turns; 0 turns it off.
     * It scales with TURRET_DEG_PER_SEC_AT_FULL_POWER, so calibrate that first.
     */
    public static double TURRET_FF_GAIN = 1.0;
    /** Smoothing time constant for the target-rate estimate, in seconds. */
    public static double TURRET_FF_FILTER_S = 0.05;
    /** ASSUMPTION: smallest power that reliably moves the CR servo (they have a dead zone around zero). */
    public static double TURRET_MIN_POWER = 0.05;
    /** Turret counts as aimed inside this many degrees (keep at or above TURRET_DEADBAND_DEG). */
    public static double AIM_TOLERANCE_DEG = 3.0;
    /** Constant offset added to the aim, in degrees, to correct any consistent miss to one side. */
    public static double AIM_TRIM_DEG = 0;
    public static double MANUAL_TURRET_POWER = 0.35;

    // ---------------------------------------------------------------- controls
    /** Fraction of full turning speed while a bumper is held (the stick is now the turret jog). */
    public static double BUMPER_ROTATE_POWER = 0.6;
    /** A trigger counts as pressed above this. */
    public static double TRIGGER_PRESS_THRESHOLD = 0.5;

    // ---------------------------------------------------------------- shooter
    /** ASSUMPTION: flywheel velocity limit and starting velocity, in encoder ticks per second. */
    public static double SHOOTER_MAX_VELOCITY = 2800;
    public static double SHOOTER_BASE_VELOCITY = 1800;
    public static double SHOOTER_VELOCITY_STEP = 50;
    public static double SHOOTER_READY_TOLERANCE = 75;

    // ---------------------------------------------------------------- feed
    /** ASSUMPTION: powers and signs for the three feed motors. */
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_TRANSFER_POWER = 0.6;
    public static double FEED_TRANSFER_POWER = 0.8;
    public static double FEED_FEEDER_POWER = 1.0;
    public static double REVERSE_POWER = -0.7;

    private enum AimSource { VISION, REMEMBERED, PRIOR }

    static class Fix {
        double bearingDeg;   // counter-clockwise positive, relative to the camera's centre line (turns with the turret)
        double rangeIn;
        double percentFound;
        String name;
        long frameNanos;
    }

    static class RobotPose {
        double xIn;
        double yIn;
        double headingDeg;
        double turretDeg; // turret angle estimate at that moment, relative to robot forward
    }

    /** Short history of odometry poses so a camera frame can be matched to where the robot WAS when it was taken. */
    static class PoseHistory {
        private static final int SIZE = 256;
        private final long[] nanos = new long[SIZE];
        private final double[] xs = new double[SIZE];
        private final double[] ys = new double[SIZE];
        private final double[] hs = new double[SIZE];
        private final double[] ts = new double[SIZE];
        private int head = 0;
        private int count = 0;

        void record(long t, double x, double y, double headingDeg, double turretDeg) {
            if (count > 0) {
                int newest = (head - 1 + SIZE) % SIZE;
                if (t <= nanos[newest]) return; // keep times strictly increasing
            }
            nanos[head] = t;
            xs[head] = x;
            ys[head] = y;
            hs[head] = headingDeg;
            ts[head] = turretDeg;
            head = (head + 1) % SIZE;
            if (count < SIZE) count++;
        }

        /** Pose at time t, interpolated; clamps to the oldest or newest sample. Null if nothing recorded yet. */
        RobotPose at(long t) {
            if (count == 0) return null;
            int newest = (head - 1 + SIZE) % SIZE;
            if (t >= nanos[newest]) return sample(newest);
            for (int k = 1; k < count; k++) {
                int older = (newest - k + SIZE) % SIZE;
                if (nanos[older] <= t) {
                    int newer = (older + 1) % SIZE;
                    double span = (double) (nanos[newer] - nanos[older]);
                    double f = span > 0 ? (double) (t - nanos[older]) / span : 0;
                    RobotPose p = new RobotPose();
                    p.xIn = xs[older] + f * (xs[newer] - xs[older]);
                    p.yIn = ys[older] + f * (ys[newer] - ys[older]);
                    p.headingDeg = normalizeDeg(hs[older] + f * normalizeDeg(hs[newer] - hs[older]));
                    p.turretDeg = ts[older] + f * (ts[newer] - ts[older]);
                    return p;
                }
            }
            return sample((head - count + SIZE) % SIZE);
        }

        private RobotPose sample(int i) {
            RobotPose p = new RobotPose();
            p.xIn = xs[i];
            p.yIn = ys[i];
            p.headingDeg = hs[i];
            p.turretDeg = ts[i];
            return p;
        }
    }

    // hardware
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx feeder;
    private DcMotorEx shooter;
    private CRServo turretServo;
    private GoBildaPinpointDriver pinpoint;
    private VisionPortal vision;
    private AprilTagProcessor aprilTag;

    // turret dead reckoning
    private double turretEstDeg;
    private double turretPower;
    private long lastTurretNanos;

    // driver state
    private boolean autoAim = true;
    private boolean flywheelOn = false;
    private double shooterSetpoint = SHOOTER_BASE_VELOCITY;
    private boolean intakeOn = false;      // Y: intake + transfer
    private boolean feedArmed = false;      // X: feeder with checks
    private boolean feedForced = false;     // right trigger: feeder with no checks
    private boolean unjamming = false;      // left trigger, held
    private String feedStatus = "idle";
    private final Edge aEdge = new Edge(), bEdge = new Edge(), xEdge = new Edge(), yEdge = new Edge();
    private final Edge upEdge = new Edge(), downEdge = new Edge(), rightEdge = new Edge(), rtEdge = new Edge();

    // targeting state
    private final PoseHistory poseHistory = new PoseHistory();
    private RobotPose pose = new RobotPose();
    private AimSource aimSource = AimSource.PRIOR;
    private double targetAngleRobotDeg;
    private double targetRateDegPerSec; // how fast targetAngleRobotDeg is changing because the robot moves
    private RobotPose prevPose;
    private long prevPoseNanos;
    private double priorAngleRobotDeg;
    private double targetRangeIn;
    private boolean haveMemory;
    private double memX, memY;
    private long memNanos;
    private long lastFrameNanos;
    private double lastBearing = Double.NaN, lastRange = Double.NaN;
    private String seenName = "-";
    private double seenPercent;
    private int clustersSeen;

    // status for telemetry
    private double desiredEst, aimError;
    private boolean targetReachable, aimed, shooterReady, manualJog;
    private double shooterTarget;

    @Override
    public void init() {
        // Used by BaseTeleOp.init() when no autonomous pose is handed over.
        startPosition = new Pose2D(DistanceUnit.INCH, START_X_IN, START_Y_IN, AngleUnit.DEGREES, START_HEADING_DEG);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        shooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turretServo = hardwareMap.get(CRServo.class, "turret");
        turretServo.setDirection(TURRET_SERVO_DIRECTION);
        turretServo.setPower(0);
        turretEstDeg = Range.clip(TURRET_START_DEG, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        turretPower = 0;
        lastTurretNanos = System.nanoTime();

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        vision = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                .addProcessor(aprilTag)
                .build();

        shooterSetpoint = SHOOTER_BASE_VELOCITY;

        super.init();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Start pose (in, in, deg)", "%.1f, %.1f, %.1f", START_X_IN, START_Y_IN, START_HEADING_DEG);
        telemetry.addLine("Turret must be physically facing forward now.");
        telemetry.update();
    }

    @Override
    public void start() {
        super.start();
        lastTurretNanos = System.nanoTime(); // don't integrate the time spent waiting in init
    }

    @Override
    public void loop() {
        // BaseTeleOp updates odometry, drives from gamepad1, calls addTelemetry(), then telemetry.update().
        // Running it first means everything below sees a fresh pose. Telemetry shows the previous loop's values.
        //
        // BaseTeleOp turns the robot with gamepad1.right_stick_x, but that stick now jogs the turret. For this one
        // call the bumpers stand in for it, then the real stick value is put back for the turret code below.
        float jogStick = gamepad1.right_stick_x;
        gamepad1.right_stick_x = bumperRotation();
        super.loop();
        gamepad1.right_stick_x = jogStick;

        long now = System.nanoTime();
        integrateTurretEstimate(now);
        pose = readPose();
        pose.turretDeg = turretEstDeg;
        poseHistory.record(now, pose.xIn, pose.yIn, pose.headingDeg, pose.turretDeg);

        updateTargeting(now);
        updateTurret();
        updateShooterAndFeed();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Pose (in, in, deg)", "%.1f, %.1f, %.1f", pose.xIn, pose.yIn, pose.headingDeg);
        telemetry.addData("Aim", "%s | auto-aim %s | manual %s",
                aimSource, autoAim ? "ON" : "off", manualJog ? "YES" : "no");
        telemetry.addData("Red clusters", "%d seen, last %s (%.0f%%)", clustersSeen, seenName, seenPercent);
        telemetry.addData("Target (deg / in)", "%.1f / %.1f   field-layout guess %.1f",
                targetAngleRobotDeg, targetRangeIn, priorAngleRobotDeg);
        telemetry.addData("Turret est / desired / error", "%.1f / %.1f / %.1f", turretEstDeg, desiredEst, aimError);
        telemetry.addData("Turret power / target rate", "%.2f / %.0f deg/s", turretPower, targetRateDegPerSec);
        telemetry.addData("Aimed / reachable", "%s / %s", aimed, targetReachable);
        telemetry.addData("Flywheel", "%s  target %.0f  actual %.0f  ready %s",
                flywheelOn ? "ON" : "off", shooterTarget, shooter.getVelocity(), shooterReady);
        telemetry.addData("Intake / feeder(checked) / force feed", "%s / %s / %s",
                intakeOn ? "ON" : "off", feedArmed ? "ARMED" : "off", feedForced ? "ON" : "off");
        telemetry.addData("Feed", feedStatus);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (feeder != null) feeder.setPower(0);
        if (turretServo != null) turretServo.setPower(0);
        if (vision != null) vision.close();
        super.stop();
    }

    // ================================================================ targeting

    private void updateTargeting(long nowNanos) {
        Fix fix = findRedCluster();
        if (fix != null && isNewFrame(fix)) {
            // Where were the robot AND the turret when this frame was taken? Camera latency can be 100 ms or more.
            long frameTime = fix.frameNanos > 0 ? fix.frameNanos : nowNanos;
            RobotPose atCapture = poseHistory.at(frameTime);
            if (atCapture == null) atCapture = pose;

            // The camera turns with the turret: its centre line points along (heading + turret angle).
            double worldAngle = Math.toRadians(atCapture.headingDeg + atCapture.turretDeg + fix.bearingDeg);
            memX = atCapture.xIn + fix.rangeIn * Math.cos(worldAngle);
            memY = atCapture.yIn + fix.rangeIn * Math.sin(worldAngle);
            memNanos = nowNanos;
            haveMemory = true;
            seenName = fix.name;
            seenPercent = fix.percentFound;
        }

        double ageS = haveMemory ? (nowNanos - memNanos) * 1e-9 : Double.POSITIVE_INFINITY;
        double pointX;
        double pointY;
        if (haveMemory && ageS < MEMORY_TIMEOUT_S) {
            pointX = memX;
            pointY = memY;
            aimSource = ageS <= VISION_FRESH_S ? AimSource.VISION : AimSource.REMEMBERED;
        } else {
            pointX = RED_HIVE_X_IN;
            pointY = RED_HIVE_Y_IN;
            aimSource = AimSource.PRIOR;
        }

        double angleNow = angleToPointDeg(pose, pointX, pointY);
        targetAngleRobotDeg = normalizeDeg(angleNow + AIM_TRIM_DEG);

        // How fast does that angle change just because the robot moved since the last loop? Both angles are
        // measured to the SAME point, so a new camera frame moving the point does not cause a spike.
        if (prevPose != null) {
            double dt = (nowNanos - prevPoseNanos) * 1e-9;
            if (dt > 0.001 && dt < 0.1) {
                double rate = normalizeDeg(angleNow - angleToPointDeg(prevPose, pointX, pointY)) / dt;
                targetRateDegPerSec += dt / (TURRET_FF_FILTER_S + dt) * (rate - targetRateDegPerSec);
            }
        }
        prevPose = pose;
        prevPoseNanos = nowNanos;

        targetRangeIn = Math.hypot(pointX - pose.xIn, pointY - pose.yIn);
        priorAngleRobotDeg = angleToPointDeg(pose, RED_HIVE_X_IN, RED_HIVE_Y_IN);
    }

    /** True if this is a camera frame we have not used yet. */
    private boolean isNewFrame(Fix f) {
        if (f.frameNanos > 0) {
            if (f.frameNanos == lastFrameNanos) return false;
            lastFrameNanos = f.frameNanos;
            return true;
        }
        // No frame timestamp available: treat identical readings as the same frame.
        boolean same = f.bearingDeg == lastBearing && f.rangeIn == lastRange;
        lastBearing = f.bearingDeg;
        lastRange = f.rangeIn;
        return !same;
    }

    /** Best upright RED cluster currently in view, or null. */
    private Fix findRedCluster() {
        Fix best = null;
        clustersSeen = 0;

        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.metadata == null || c.metadata.name == null || c.ftcPose == null) continue;

            if (!c.metadata.name.toUpperCase().startsWith("R")) continue; // blue hive
            if (Math.abs(c.ftcPose.roll) >= 90) continue;                 // cell is tipped down, not scorable
            clustersSeen++;

            Fix f = new Fix();
            f.bearingDeg = c.ftcPose.bearing; // counter-clockwise positive: the angle the camera must turn left
            f.rangeIn = c.ftcPose.range;
            f.percentFound = c.percentClusterFound;
            f.name = c.metadata.name;
            f.frameNanos = c.frameAcquisitionNanoTime;

            if (best == null || f.percentFound > best.percentFound) best = f;
        }
        return best;
    }

    private RobotPose readPose() {
        // Read straight from the Pinpoint device that BaseTeleOp already updates each loop.
        // If OdometryHolonomicDrivetrain exposes a pose getter, you can swap it in here.
        Pose2D p = pinpoint.getPosition();
        RobotPose r = new RobotPose();
        r.xIn = p.getX(DistanceUnit.INCH);
        r.yIn = p.getY(DistanceUnit.INCH);
        r.headingDeg = p.getHeading(AngleUnit.DEGREES);
        return r;
    }

    /** Angle from robot forward to the point, counter-clockwise positive, in (-180, 180]. */
    static double angleToPointDeg(RobotPose p, double x, double y) {
        return normalizeDeg(Math.toDegrees(Math.atan2(y - p.yIn, x - p.xIn)) - p.headingDeg);
    }

    // ================================================================ turret (direct CRServo control)

    private void updateTurret() {
        // D-pad right: the turret is physically facing forward, so reset the estimate.
        if (rightEdge.rising(gamepad1.dpad_right)) {
            turretEstDeg = Range.clip(TURRET_START_DEG, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        }

        if (aEdge.rising(gamepad1.a)) autoAim = !autoAim;

        manualJog = Math.abs(gamepad1.right_stick_x) > 0.1;
        aimed = false;
        targetReachable = false;
        desiredEst = turretEstDeg;
        aimError = 0;

        if (manualJog) {
            // Stick right = clockwise = negative angle direction.
            setTurretPower(-gamepad1.right_stick_x * MANUAL_TURRET_POWER);
            return;
        }

        if (!autoAim) {
            setTurretPower(0);
            return;
        }

        double soft = softLimit();
        desiredEst = targetAngleRobotDeg;
        targetReachable = Math.abs(desiredEst) <= soft;
        double clamped = Range.clip(desiredEst, -soft, soft);

        aimError = clamped - turretEstDeg;
        double p = 0;
        if (Math.abs(aimError) > TURRET_DEADBAND_DEG) {
            p = Range.clip(aimError * TURRET_KP, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            if (Math.abs(p) < TURRET_MIN_POWER) p = Math.copySign(TURRET_MIN_POWER, aimError);
        }

        // Feed-forward: keep up with a target that is moving because the robot is turning or driving.
        double ff = 0;
        if (targetReachable && Math.abs(targetRateDegPerSec) >= FF_MIN_RATE_DEG_PER_SEC) {
            ff = TURRET_FF_GAIN * targetRateDegPerSec / TURRET_DEG_PER_SEC_AT_FULL_POWER;
        }
        setTurretPower(Range.clip(p + ff, -TURRET_MAX_POWER, TURRET_MAX_POWER));
        aimed = targetReachable && Math.abs(aimError) <= AIM_TOLERANCE_DEG;
    }

    /** Advances the angle estimate using the power that was commanded during the previous loop. */
    private void integrateTurretEstimate(long now) {
        double dt = (now - lastTurretNanos) * 1e-9;
        lastTurretNanos = now;
        dt = Range.clip(dt, 0, 0.1); // a stalled loop must not integrate a huge gap
        turretEstDeg += turretPower * TURRET_DEG_PER_SEC_AT_FULL_POWER * dt;
        turretEstDeg = Range.clip(turretEstDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
    }

    /** Sends power to the turret servo, refusing to push further past the soft limits. */
    private void setTurretPower(double requested) {
        double p = Range.clip(requested, -1, 1);
        double soft = softLimit();
        if (turretEstDeg <= -soft && p < 0) p = 0;
        if (turretEstDeg >= soft && p > 0) p = 0;
        turretPower = p;
        turretServo.setPower(p);
    }

    /** Ignore target-rate readings below this, so odometry noise does not make the stopped turret creep. */
    private static final double FF_MIN_RATE_DEG_PER_SEC = 3.0;

    private double softLimit() {
        return Math.max(0, TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG);
    }

    // ================================================================ shooter and feed

    private void updateShooterAndFeed() {
        if (bEdge.rising(gamepad1.b)) flywheelOn = !flywheelOn;
        if (yEdge.rising(gamepad1.y)) intakeOn = !intakeOn;
        if (xEdge.rising(gamepad1.x)) feedArmed = !feedArmed;
        if (rtEdge.rising(gamepad1.right_trigger > TRIGGER_PRESS_THRESHOLD)) feedForced = !feedForced;
        if (upEdge.rising(gamepad1.dpad_up)) shooterSetpoint += SHOOTER_VELOCITY_STEP;
        if (downEdge.rising(gamepad1.dpad_down)) shooterSetpoint -= SHOOTER_VELOCITY_STEP;
        unjamming = gamepad1.left_trigger > TRIGGER_PRESS_THRESHOLD;

        shooterSetpoint = Range.clip(shooterSetpoint, 0, SHOOTER_MAX_VELOCITY);
        shooterTarget = shooterSetpoint;

        if (flywheelOn && shooterTarget > 0) {
            shooter.setVelocity(shooterTarget);
        } else {
            shooter.setPower(0);
        }

        shooterReady = flywheelOn && shooterTarget > 0
                && Math.abs(shooter.getVelocity() - shooterTarget) <= SHOOTER_READY_TOLERANCE;

        // With auto-aim on, require the turret to be on a target the camera has actually seen.
        boolean aimOk = !autoAim || (aimed && aimSource != AimSource.PRIOR);
        boolean checkedFeedNow = feedArmed && shooterReady && aimOk;
        boolean feeding = feedForced || checkedFeedNow;

        if (unjamming) {
            intake.setPower(REVERSE_POWER);
            transfer.setPower(REVERSE_POWER);
            feeder.setPower(REVERSE_POWER);
            feedStatus = "UNJAM";
        } else if (feeding) {
            intake.setPower(intakeOn ? INTAKE_POWER : 0);
            transfer.setPower(FEED_TRANSFER_POWER);
            feeder.setPower(FEED_FEEDER_POWER);
            feedStatus = feedForced ? "FEEDING (forced)" : "FEEDING";
        } else {
            intake.setPower(intakeOn ? INTAKE_POWER : 0);
            transfer.setPower(intakeOn ? INTAKE_TRANSFER_POWER : 0);
            feeder.setPower(0);
            if (!feedArmed) {
                feedStatus = intakeOn ? "intaking" : "idle";
            } else if (!shooterReady) {
                feedStatus = "armed, waiting: flywheel not at speed";
            } else if (!aimed) {
                feedStatus = "armed, waiting: turret not on target";
            } else {
                feedStatus = "armed, waiting: target is only the field-layout guess (camera has not seen it)";
            }
        }
    }

    // ================================================================ helpers

    /** Remembers the last state of a button so a press can be detected once. */
    private static class Edge {
        private boolean prev;

        boolean rising(boolean now) {
            boolean edge = now && !prev;
            prev = now;
            return edge;
        }
    }

    /** Turning command for BaseTeleOp, in "stick" units: right bumper = clockwise, left = counter-clockwise. */
    private float bumperRotation() {
        float r = 0;
        if (gamepad1.right_bumper) r += (float) BUMPER_ROTATE_POWER;
        if (gamepad1.left_bumper) r -= (float) BUMPER_ROTATE_POWER;
        return r;
    }

    /** Wraps an angle to (-180, 180]. */
    static double normalizeDeg(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}