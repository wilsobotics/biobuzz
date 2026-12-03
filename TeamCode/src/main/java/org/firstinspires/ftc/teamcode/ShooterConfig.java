package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every shooter value the AutoTuner can measure or that a human sets by hand, exposed to the
 * Slothboard as live configuration variables.
 *
 * Same contract as {@link DriveConfig} and {@link IntakeConfig}: the fields are static because the
 * dashboard writes them directly, and {@link Shooter} reads them on its next loop. AutoTuner phase 8
 * writes the four it can measure (flywheel kV, flywheel kP, turret direction, turret friction
 * floor); everything else stays a human choice.
 *
 * The defaults are order-of-magnitude guesses, not measured numbers.
 */
@Config
public class ShooterConfig {
    // ---- flywheel velocity loop (ticks/s in, -1..1 power out) ----
    public static double flywheelKv = 0.00020;   // power per tick/s; AutoTuner: 1 / measured top speed
    public static double flywheelKp = 0.00040;   // power per tick/s of error
    public static double flywheelKi = 0.0;
    public static double flywheelKd = 0.0;
    public static double flywheelKa = 0.0;       // unused: the loop targets a speed, not a ramp
    public static double flywheelKs = 0.0;       // static-friction offset added to every output
    public static double flywheelMaxI = 0.30;    // integral clamp, in power
    /** Speeds above this are refused, so a bad table row cannot command a runaway flywheel. */
    public static double flywheelMaxVelocity = 4000.0;

    // ---- turret (encoder ticks, absolute field angle) ----
    public static double turretKp = 0.010;       // power per tick of error
    public static double turretKi = 0.0;
    public static double turretKd = 0.0;
    public static double turretKv = 0.0;
    public static double turretMaxI = 0.20;
    public static double turretMaxPower = 0.80;  // ceiling on the servo pair
    public static double turretMinPower = 0.10;  // friction floor; AutoTuner measures it
    public static boolean turretReversed = false; // AutoTuner learns it from the encoder
    /** How far either side of zero the turret may turn, in encoder ticks. */
    public static double turretWrapTicks = 5000.0;
    /** Encoder ticks per radian of turret yaw. PLACEHOLDER: measure it (360 deg / ticks). */
    public static double turretRadiansToTicks = 1.0;
    /**
     * Set true only once turretRadiansToTicks is a measurement. Until then the turret is parked and
     * shots use the fixed presets, because commanding it in placeholder units aims it nowhere.
     */
    public static boolean turretCalibrated = false;
    /**
     * How close the turret has to be, in degrees, for ready() and atBallYaw(). Kept in degrees on
     * purpose: a tick tolerance is meaningless until turretRadiansToTicks is measured, and the
     * vision gate in particular must not accept a turret that is swung at the goal.
     */
    public static double turretToleranceDeg = 3.0;

    // ---- hood ----
    /** Hood mapping: the servo positions for the two angles it can reach. */
    public static double hoodLowerAngle = 10.0;
    public static double hoodLowerPos = 0.0;
    public static double hoodUpperAngle = 25.0;
    public static double hoodUpperPos = 1.0;
    /** TeleOp: how far one D-pad up/down press moves the hood, in degrees. */
    public static double teleopHoodStepDeg = 2.0;
    /** TeleOp: turret power while D-pad right is held (left = the negative). Flip the sign if reversed. */
    public static double teleopTurretPower = 0.3;

    // ---- presets ----
    /** Straight-ahead shot used when no ballistics solution is available. */
    public static double flowerFlywheelVelocity = 700.0;
    public static double flowerHoodAngle = 20.0;
    public static double failsafeFlywheelVelocity = 1000.0;
    public static double failsafeHoodAngle = 20.0;

    // ---- vision ----
    /**
     * Turret yaw, relative to the robot's front, where the ball camera looks at the floor.
     * {@link Shooter.State#OFF} parks the turret here so ball frames can be trusted.
     *
     * Keep this equal to {@code PerceptionConfig.TURRET_BALL_YAW_DEG}: that one is the camera's
     * mounting yaw used to project detections, this one is where the turret has to sit for that
     * projection to be true.
     */
    public static double ballAimYawDeg = 0.0;

    public static double flywheelTolerance = 60.0;   // ticks/s, for ready()
}
