
 package org.firstinspires.ftc.teamcode.code.opmodes.autons;


 import com.acmerobotics.dashboard.config.Config;
 import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
 import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
 import com.qualcomm.robotcore.eventloop.opmode.OpMode;
 import com.qualcomm.robotcore.hardware.DcMotorEx;
 import com.qualcomm.robotcore.hardware.Servo;
 import com.qualcomm.robotcore.util.ElapsedTime;

 import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
 import org.firstinspires.ftc.teamcode.code.parts.Motor;
 import org.firstinspires.ftc.teamcode.code.parts.Pusher;
 import org.firstinspires.ftc.teamcode.code.parts.Shooter;
 import org.firstinspires.ftc.teamcode.code.helpers.AutoPoseHandoff;
 import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
 import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;
 import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;
 import org.firstinspires.ftc.teamcode.system.PathServer;

 import java.util.Arrays;

 @Config
 @Autonomous(name = "Basic Path Planner Auto", group = "Autonomous", preselectTeleOp = "Basic TeleOp") //settings > opmode auto q
 public class BasicPathPlannerAuto extends OpMode {
     private OdometryHolonomicDrivetrain driveTrain;
     private Motor intake;
     private Shooter pollenShooter;
     private Pusher pollenPusher;

     public Pose2D[] positions;
     public PathServer.Tag[] tags;
     private int lastTagIndex = 0;
     private final ElapsedTime shootTimer = new ElapsedTime();
     private final ElapsedTime runtime = new ElapsedTime();
     private double lastTime = 0;
     private double pauseTimeLeft = 0;
     private int pausedIndex = -1;
     private int shotsPushed = 0;
     private int pathVelocity;
     private boolean shooting = false;
     private boolean routeFinished = false;
     private boolean autoStarted = false;

     private final double SHOOTER_RPM = 3200;
     private final int PUSHER_WAIT_TIME = 3000;

     @Override
     public void init() {
         driveTrain = new OdometryHolonomicDrivetrain(
                 hardwareMap.get(DcMotorEx.class, "backLeft"),
                 hardwareMap.get(DcMotorEx.class, "backRight"),
                 hardwareMap.get(DcMotorEx.class, "frontLeft"),
                 hardwareMap.get(DcMotorEx.class, "frontRight"),
                 new GoBildaPinpointOdometry(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"))
         );

         intake = new Motor(hardwareMap.get(DcMotorEx.class, "intake"));
         pollenShooter = new Shooter(
                 hardwareMap.get(DcMotorEx.class, "pollenShooter"), DcMotorEx.Direction.REVERSE);
         pollenPusher = new Pusher(hardwareMap.get(Servo.class, "pollenPusher"));

         PathServer.startServer();
     }

     @Override
     public void init_loop() {
         driveTrain.updatePosition();
         PathServer.setRobotPose(driveTrain.getPosition());
     }

     @Override
     public void start() {
         autoStarted = true;
         runtime.reset();
         lastTime = 0;
         pauseTimeLeft = 0;
        lastTagIndex = 0;
        shotsPushed = 0;
        shooting = false;
        routeFinished = false;
        positions = PathServer.getPath();
        tags = PathServer.getTags();
        Arrays.sort(tags);

        if (positions.length == 0) {
            routeFinished = true;
            driveTrain.stop();
            telemetry.addLine("No path uploaded. Upload a path before starting this auto.");
            telemetry.update();
            return;
        }

         pathVelocity = (int) (PathServer.getVelocity() * BasicHolonomicDrivetrain.FORWARD_COUNTS_PER_INCH);
         driveTrain.setVelocity(pathVelocity);
         driveTrain.setPosition(PathServer.getStartPose());
         driveTrain.setTolerance(PathServer.getTolerance());
         driveTrain.setPositionDrive(positions);
     }


     @Override
     public void loop() {
         driveTrain.updatePosition();
         Pose2D pos = driveTrain.getPosition();
         PathServer.setRobotPose(pos);

         double curTime = runtime.seconds();
         double dt = curTime - lastTime;
         lastTime = curTime;

         if (routeFinished) return;

         if (shooting) {
             driveTrain.setPositionDrive(pausedIndex == 0
                     ? PathServer.getStartPose() : positions[pausedIndex - 1]);
             boolean pollenPusherWasBusy = pollenPusher.getState() != 0;
             pollenPusher.update(false);
             if (pollenPusherWasBusy && pollenPusher.getState() == 0) {
                 shootTimer.reset();
             }

             if (shotsPushed <= 1) {
                 intake.setMotorPower(0);
             } else if (shotsPushed > 1) {
                 intake.setMotorPower(0.25);
             }

             if (shotsPushed < 5 && pollenPusher.getState() == 0 && shootTimer.milliseconds() >= PUSHER_WAIT_TIME) {
                 pollenPusher.update(true);
                 shotsPushed++;
             }

             if (shotsPushed == 5 && pollenPusher.getState() == 0) {
                 intake.setMotorPower(0.25);
                 pollenShooter.setShooterVelocity(0);
                 shooting = false;
                 if (pausedIndex < positions.length) {
                     // stop() clears the drivetrain's velocity, so restore the active path speed
                     // before restarting the waypoint follower.
                     driveTrain.setVelocity(pathVelocity);
                     driveTrain.setPositionDrive(positions, pausedIndex);
                 } else {
                     routeFinished = true;
                     driveTrain.stop();
                 }
             }
             return;
         }

         if (pauseTimeLeft > 0) {
             pauseTimeLeft -= dt;
             if (pauseTimeLeft <= 0) {
                 pauseTimeLeft = 0;
                 if (pausedIndex < positions.length) {
                     driveTrain.setPositionDrive(positions, pausedIndex);
                 } else {
                     routeFinished = true;
                     driveTrain.stop();
                 }
             } else {
                 driveTrain.setPositionDrive(pausedIndex == 0
                         ? PathServer.getStartPose() : positions[pausedIndex - 1]);
             }
             return;
         }

         driveTrain.drive();
         int nextPointIndex = driveTrain.getNextPointIndex();
         int reachedPointIndex = nextPointIndex;
         if (nextPointIndex == positions.length - 1 && !driveTrain.isDriving()) {
             reachedPointIndex = positions.length;
         }

         while (lastTagIndex < tags.length && tags[lastTagIndex].index <= reachedPointIndex) {
             PathServer.Tag currTag = tags[lastTagIndex++];
             switch (currTag.name) {
                 case "velocity": {
                     // Path Planner v2 velocity tags are percentages of the base speed.
                     double fraction = currTag.value <= 1.0 ? currTag.value : currTag.value / 100.0;
                     if (fraction <= 0) fraction = 1.0;
                     fraction = Math.min(1.0, fraction);
                     pathVelocity = (int) (PathServer.getVelocity() * fraction
                             * BasicHolonomicDrivetrain.FORWARD_COUNTS_PER_INCH);
                     driveTrain.setVelocity(pathVelocity);
                     break;
                 }
                 case "pause":
                     if (currTag.value <= 0) break;
                     pauseTimeLeft = currTag.value;
                     pausedIndex = Math.max(0, Math.min(currTag.index, positions.length));
                     driveTrain.setPositionDrive(pausedIndex == 0
                             ? PathServer.getStartPose() : positions[pausedIndex - 1]);
                     break;
                 case "shoot":
                     if (currTag.value > 0) {
                         pausedIndex = Math.max(0, Math.min(currTag.index, positions.length));
                         shotsPushed = 0;
                         shooting = true;
                         intake.setMotorPower(0.25);
                         pollenShooter.setShooterVelocity(SHOOTER_RPM * 28.0 / 60.0);
                         shootTimer.reset();
                         telemetry.addData("pollen shooter rpm", pollenShooter.getShooterVelocity() * 60 / 28);
                         telemetry.update();
                         driveTrain.stop();
                     }
                     break;
                 case "reset":
                     pollenPusher.home();
                     break;
                 default:
                     break;
             }
             if (shooting || pauseTimeLeft > 0) {
                 telemetry.addData("pollen shooter rpm", pollenShooter.getShooterVelocity() * 60 / 28);
                 telemetry.update();
             };

         }
     }

     @Override
     public void stop() {
         if (autoStarted) {
             driveTrain.updatePosition();
             AutoPoseHandoff.save(driveTrain.getPosition());
         }
         intake.setMotorPower(0);
         pollenShooter.setShooterVelocity(0);
         pollenPusher.home();
         PathServer.stopServer();
     }
 }
