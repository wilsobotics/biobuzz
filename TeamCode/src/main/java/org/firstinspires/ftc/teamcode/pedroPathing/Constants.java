package org.firstinspires.ftc.teamcode.pedroPathing;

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
 * The Pedro 3 follower for this robot: Pedro's own mecanum drive and Pinpoint localizer, and the
 * Foresight path algorithm. {@code opmodes.RobotHooks.createFollower} builds it from here.
 *
 * Each block below is what one AutoTune procedure prints ({@link Tuning}). The procedures run from
 * the Pedro web UI at http://192.168.43.1:10158 on the robot's Wi-Fi, not from a Driver Station
 * OpMode list; the robot can move without pressing START there, so keep it on blocks or clear.
 * Run them in order and paste each printed block over the one here:
 *   1. Mecanum Tuner   - motor names + directions (filled in from TeleOpDriver; confirm them).
 *   2. Pinpoint Tuner  - pod directions and pod offsets. The offsets below are still the SDK
 *                        sample's -84 / -168 mm, NOT this robot: measure before trusting any pose.
 *   3. Foresight Tuner - speeds, decelerations, braking and gains. Everything in foresightConfig
 *                        is a placeholder until this runs; don't run real paths before it.
 *   4. Tests           - hold, line and curve tests to check the result.
 * After step 2, give TeleOp the same values: offsets into Localization.Config (podOffsetXmm/Ymm, in mm),
 * directions into DriveConfig (xPodForward/yPodForward; Localization reads its directions from there).
 *
 * Conventions (Pedro's, not TeleOpDriver's): inches, +x forward, +y LEFT, heading CCW+. Pedro's
 * Mecanum mixes strafe +left and turn +CCW itself, so only the motor directions belong here.
 */
public final class Constants {
    private Constants() {
    }

    /** Same names and directions as TeleOpDriver (left side reversed). */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FrontLeftMotor");
        c.frontRightName.set("FrontRightMotor");
        c.backLeftName.set("BackLeftMotor");
        c.backRightName.set("BackRightMotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /** Name "odo" and 4-bar pods as in Localization. Offsets/directions: replace with the Pinpoint Tuner's. */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-84.0 / 25.4);    // TODO(robot): SDK sample value, measure
        c.yPodOffset.set(-168.0 / 25.4);   // TODO(robot): SDK sample value, measure
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /**
     * PLACEHOLDERS, in the shape the Foresight Tuner prints. Conservative guesses so a test path
     * moves slowly rather than violently; replace the whole block with the tuner's output.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.1);
        Controller secondaryTranslationalForward = Controller.proportional(0.05);
        Controller primaryTranslationalLateral = Controller.proportional(0.1);
        Controller secondaryTranslationalLateral = Controller.proportional(0.05);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.05));
        c.brake.set(Controller.proportionalFeedforward(0.05));

        c.headingFeedback.set(Controller.proportional(1.0));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.01));

        c.linearBrakeCoefficients.set(Matrix.diag(0.05, 0.05));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        c.maxAchievableForwardVelocity.set(60.0);
        c.maxAchievableStrafeVelocity.set(50.0);
        c.naturalForwardDeceleration.set(40.0);
        c.naturalStrafeDeceleration.set(40.0);
    });

    public static Mecanum drivetrain(HardwareMap hw) {
        return new Mecanum(hw, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap hw) {
        return new PinpointLocalizer(hw, localizerConfig);
    }

    public static Foresight algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hw) {
        return new Follower(localizer(hw), drivetrain(hw), algorithm());
    }
}
