package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// Pedro Pathing robot constants: the one file to fill in for your robot. Run the tuners in
// Tuning.java through AutoTune (http://192.168.43.1:10158 while connected to the robot) and paste
// the generated configs here. Using something other than a Pinpoint or Mecanum? Change create().
public class Constants {
    // TODO: set to true once all three tuners are done. Until then the planner is not sent the speed
    // limits below (they are not your robot's) and OpModes show a warning in telemetry.
    public static final boolean PEDRO_TUNED = false;

    // Same names and directions as BasicHolonomicDrivetrain. TODO: confirm with the Mecanum tuner.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("frontLeft");
                c.frontRightName.set("frontRight");
                c.backLeftName.set("backLeft");
                c.backRightName.set("backRight");
                c.frontLeftDirection.set(DcMotorEx.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorEx.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorEx.Direction.REVERSE);
                c.backRightDirection.set(DcMotorEx.Direction.FORWARD);

                c.manualBrakeMode.set(true);
            }
    );

    // TODO: put the offsets from the Pinpoint tuner here. Every OpMode that uses Pedro or
    // PathPlanLegacy reads them from here, so this is the only copy. Pod directions go below.
    public static final double X_POD_OFFSET_INCHES = 0;
    public static final double Y_POD_OFFSET_INCHES = 0;

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.931376780111959); //-3.30709
        c.yPodOffset.set(-5.368459506297675); //-6.1338583
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // TODO: replace with the output of the Foresight tuner. These numbers are from another robot and
    // are only a starting point so the code runs; your robot will not follow paths well until tuned.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c ->
//                Controller primaryTranslationalForward = Controller.proportional(0.3839311031683409);
//                Controller secondaryTranslationalForward = Controller.proportional(0.14185228379268575);
//                Controller primaryTranslationalLateral = Controller.proportional(0.5818701636724144);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.21498547761983483);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.01280597892601108));
//                c.brake.set(Controller.proportionalFeedforward(0.010885082087109418));
//
//                c.headingFeedback.set(Controller.proportional(7.222633278655314));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05855290463912122, 0.0047427233096400696));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.09680435641764054, 0.048774997795879585));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016249787489419178, 0.0021564408959034256));
//
//                c.maxAchievableForwardVelocity.set(76.97089871346982);
//                c.maxAchievableStrafeVelocity.set(57.37803304172739);
//                c.naturalForwardDeceleration.set(28.184084156498187);
//                c.naturalStrafeDeceleration.set(62.665075412593474);
            {
                Controller primaryTranslationalForward = Controller.proportional(3.3394375739917774);
                Controller secondaryTranslationalForward = Controller.proportional(1.233832952174586);
                Controller primaryTranslationalLateral = Controller.proportional(43.0296519729228);
                Controller secondaryTranslationalLateral = Controller.proportional(15.898306630518578);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.06286614305850818));
                c.brake.set(Controller.proportionalFeedforward(0.05343622159973196));

                c.headingFeedback.set(Controller.proportional(15.590009176759963));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05176887626529014, 0.012993866265091294));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06568670742524288, 0.29992320418644564));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016901678350272197, -7.919889727458809E-4));

                c.maxAchievableForwardVelocity.set(23.60822416564312);
                c.maxAchievableStrafeVelocity.set(0.05582699382033933);
                c.naturalForwardDeceleration.set(48.51261920944883);
                c.naturalStrafeDeceleration.set(42.353334214048864);
            }

    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
