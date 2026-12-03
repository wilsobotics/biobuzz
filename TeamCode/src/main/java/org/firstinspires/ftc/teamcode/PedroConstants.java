package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * The Pedro 3 Follower for this robot: the mecanum drive, the Pinpoint and the Foresight path
 * algorithm. Built once per OpMode by {@code opmodes.RobotHooks.createFollower}.
 *
 * Hardware facts are not repeated here. Motor names and directions match TeleOpDriver, and the
 * Pinpoint name, pod offsets and pod directions come from Localization.Config (plus the directions
 * the AutoTuner saved), so measuring the pods once fixes TeleOp and Pedro together.
 *
 * Everything below "tuning" is a starting guess, not a measurement. The follower runs with these
 * values but will overshoot, drift or crawl until they are tuned on the robot:
 *   1. Measure the pod offsets (Localization.Config, still the SDK sample's -84 / -168 mm).
 *   2. MAX_*_VELOCITY: drive flat out forward / sideways and read the top speed (in/s).
 *   3. NATURAL_*_DECELERATION: from top speed, cut power and measure how fast it coasts down (in/s^2).
 *   4. Translational, heading, then brake/coast gains, on straight lines and then curves.
 * Values edited on FTC Dashboard ("Pedro") apply the next time an OpMode builds the follower.
 */
@Config("Pedro")
public final class PedroConstants {
    private PedroConstants() {
    }

    // ---- tuning: drivetrain limits (starting guesses from the path planner's robot) ----
    public static double MAX_FORWARD_VELOCITY = 75;        // in/s
    public static double MAX_STRAFE_VELOCITY = 65;         // in/s
    public static double NATURAL_FORWARD_DECELERATION = 60; // in/s^2
    public static double NATURAL_STRAFE_DECELERATION = 60;  // in/s^2

    // ---- tuning: Foresight gains ----
    public static double HEADING_P = 0.6, HEADING_D = 0.015;
    public static double FORWARD_P = 0.1, STRAFE_P = 0.1;
    public static double BRAKE_P = 0.025, COAST_P = 0.025;
    public static double LINEAR_BRAKE = 0.005, QUADRATIC_BRAKE = 0.0005;
    public static double HEADING_BRAKE_QUADRATIC = 0.004, HEADING_BRAKE_LINEAR = 0.02;

    public static Follower createFollower(HardwareMap hw) {
        MecanumConfig drive = new MecanumConfig(c -> {
            c.frontLeftName.set("FrontLeftMotor");
            c.backLeftName.set("BackLeftMotor");
            c.frontRightName.set("FrontRightMotor");
            c.backRightName.set("BackRightMotor");
            // Same as TeleOpDriver: the left side is reversed.
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        });

        Localization.Config odo = new Localization.Config();
        TuneStore.loadLocalization(hw.appContext, odo);   // pod directions the AutoTuner measured
        PinpointConfig pinpoint = new PinpointConfig(c -> {
            c.name.set(odo.deviceName);
            // Pedro hands these straight to GoBildaPinpointDriver.setOffsets, as Localization does.
            c.xPodOffset.set(odo.podOffsetXmm);
            c.yPodOffset.set(odo.podOffsetYmm);
            c.offsetUnits.set(DistanceUnit.MM);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodDirection.set(odo.xPodForward ? GoBildaPinpointDriver.EncoderDirection.FORWARD
                    : GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(odo.yPodForward ? GoBildaPinpointDriver.EncoderDirection.FORWARD
                    : GoBildaPinpointDriver.EncoderDirection.REVERSED);
        });

        ForesightConfig foresight = new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.pid(HEADING_P, 0.0, HEADING_D));
            c.forwardTranslational.set(Controller.pid(FORWARD_P, 0.0, 0.0));
            c.strafeTranslational.set(Controller.pid(STRAFE_P, 0.0, 0.0));
            c.brake.set(Controller.pid(BRAKE_P, 0.0, 0.0));
            c.coast.set(Controller.pid(COAST_P, 0.0, 0.0));
            c.linearBrakeCoefficients.set(Matrix.diag(Vector2D.cartesian(LINEAR_BRAKE, LINEAR_BRAKE)));
            c.quadraticBrakeCoefficients.set(Matrix.diag(Vector2D.cartesian(QUADRATIC_BRAKE, QUADRATIC_BRAKE)));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_BRAKE_QUADRATIC, HEADING_BRAKE_LINEAR));
            c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(NATURAL_FORWARD_DECELERATION);
            c.naturalStrafeDeceleration.set(NATURAL_STRAFE_DECELERATION);
        });

        return new Follower(new PinpointLocalizer(hw, pinpoint), new Mecanum(hw, drive),
                new Foresight(foresight));
    }
}
