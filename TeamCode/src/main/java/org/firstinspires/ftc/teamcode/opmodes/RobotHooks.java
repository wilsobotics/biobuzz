package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.FieldMap;
import org.firstinspires.ftc.teamcode.Localization;

/**
 * The one place our code builds robot parts that other subsystems own.
 *
 * <h2>Why this is not a stub any more</h2>
 * The match auto ({@code FlowerHiveAuto}) needs a Pedro {@link Follower}; the merged branch left
 * this method throwing, which meant the autonomous crashed in INIT and could not run at all. Pedro 3
 * ships the follower as pure maths over two interfaces - a {@link com.pedropathing.localization.Localizer}
 * and a {@link com.pedropathing.drivetrain.Drivetrain} - so the robot-specific halves live here:
 * {@link PinpointLocalizer} reads the team's Pinpoint, {@link MecanumDrivetrain} drives the team's
 * four motors. That also means the auto and the TeleOp share one pose source.
 *
 * <h2>Constants</h2>
 * The follower's constraints are starting values, not tuned ones: 60 in/s and 40 in/s^2 are safe
 * for a 12 V mecanum on the FTC tiles. They are the first thing to change if the auto drives too
 * slowly or overshoots.
 */
public final class RobotHooks {
    private RobotHooks() {
    }

    /** Top speed the follower plans for, inches per second. */
    private static final double MAX_VELOCITY = 60.0;
    private static final double MAX_ACCELERATION = 40.0;
    private static final double MAX_DECELERATION = 40.0;
    private static final double MAX_PATH_SPEED = 60.0;

    public static Follower createFollower(HardwareMap hardwareMap) {
        // No telemetry: initialise(..., false) never writes to it, and the autonomous has its own.
        Localization localization = new Localization(hardwareMap, null);
        // Anchor the Pinpoint at the field origin; the auto immediately calls setPose(start) with
        // its alliance's tile.
        localization.initialise(FieldMap.pose(0, 0, 0), false);

        PinpointLocalizer localizer = new PinpointLocalizer(localization);
        MecanumDrivetrain drivetrain = new MecanumDrivetrain(hardwareMap);
        return new Follower(localizer, drivetrain, new Foresight(foresightConfig()));
    }

    /**
     * The follower's control configuration.
     *
     * Every field has to be set: Pedro marks them all as required and throws at construction time if
     * one is missing (which is what {@code PedroFollowerTest} exists to catch, since on the field it
     * would only show up as a crash in INIT). The numbers are conservative starting points.
     */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(new com.pedropathing.config.Configuration<ForesightConfig>() {
            @Override
            public void configure(ForesightConfig c) {
                // feedback
                c.headingFeedback.set(new PIDController(0.9, 0.0, 0.02));
                c.headingStaticFF.set(new PIDController(0.02, 0.0, 0.0));
                c.forwardTranslational.set(new PIDController(0.06, 0.0, 0.002));
                c.strafeTranslational.set(new PIDController(0.06, 0.0, 0.002));
                c.brake.set(new PIDController(0.06, 0.0, 0.0));
                c.coast.set(new PIDController(0.03, 0.0, 0.0));

                // hold
                c.holdPointTranslationalScaling.set(1.0);
                c.holdPointHeadingScaling.set(1.0);
                c.maxBrakingPower.set(1.0);

                // constraints
                c.maxVelocityConstraint.set(MAX_VELOCITY);
                c.maxAccelerationConstraint.set(MAX_ACCELERATION);
                c.maxDecelerationConstraint.set(MAX_DECELERATION);
                c.maxPathSpeed.set(MAX_PATH_SPEED);
                c.maxDecelerationScale.set(1.0);
                c.brakeAggression.set(1.0);
                c.coastDownToVelocity.set(1.0);
                c.headingDeviationTolerance.set(0.05);
                c.translationalDeviationTolerance.set(0.5);
                c.brakeAtEnd.set(true);
                c.pathSkip.set(false);
                c.headingDriveRatio.set(0.5);

                // brake model: linear terms only, no quadratic correction
                c.linearBrakeCoefficients.set(com.pedropathing.math.Matrix.diag(1.0, 1.0));
                c.quadraticBrakeCoefficients.set(com.pedropathing.math.Matrix.zero(2));
                c.headingBrakeCoefficients.set(com.pedropathing.math.Vector2D.cartesian(1.0, 1.0));
                c.cosineScale.set(true);

                // achievable speeds, from the drivetrain's gearing
                c.maxAchievableForwardVelocity.set(MAX_VELOCITY);
                c.maxAchievableStrafeVelocity.set(MAX_VELOCITY);
                c.naturalForwardDeceleration.set(20.0);
                c.naturalStrafeDeceleration.set(20.0);

                // path completion
                c.minCorrectionDistance.set(0.5);
                c.parametricTConstraint.set(0.01);
                c.headingConstraint.set(0.02);
                c.translationalConstraint.set(0.5);
                c.velocityConstraint.set(1.0);
                c.timeoutConstraint.set(30.0);
            }
        });
    }
}
