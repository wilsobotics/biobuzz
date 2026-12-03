package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

/**
 * Stores the AutoTuner's results on the Control Hub, so a match run never needs a tuning run.
 *
 * The robot reads the live values straight out of the {@code @Config} classes
 * ({@link DriveConfig}, {@link IntakeConfig}, {@link ShooterConfig}), so loading at construction
 * writes the saved numbers into exactly the fields the dashboard shows and the mechanisms read.
 * That keeps one source of truth: what you see on the Slothboard is what the robot runs.
 *
 * Everything lives in one SharedPreferences file, keyed by subsystem. Each load is defensive: a
 * missing key keeps the compiled default, and a value outside the range below is ignored rather
 * than trusted, so a bad save cannot hand the driver a nonsense gain.
 */
final class TuneStore {

    /** Bumping this name throws away every saved value (a "factory reset" of the tuning). */
    private static final String PREFS_NAME = "biobuzz_tuning_v2";

    // ---- drive (DriveConfig) ----
    private static final String K_KP_TRANSLATIONAL = "drive.kpTranslational";
    private static final String K_KP_HEADING = "drive.kpHeading";
    private static final String K_MIN_HOLD_POWER = "drive.minHoldPower";
    private static final String K_HOLD_POSITION_DEADBAND = "drive.holdPositionDeadbandMm";
    private static final String K_HOLD_HEADING_DEADBAND = "drive.holdHeadingDeadbandRad";
    private static final String K_JOYSTICK_ENGAGE = "drive.joystickEngageDeadband";
    private static final String K_JOYSTICK_RELEASE = "drive.joystickReleaseDeadband";
    private static final String K_X_POD_FORWARD = "drive.xPodForward";
    private static final String K_Y_POD_FORWARD = "drive.yPodForward";

    // ---- intake (IntakeConfig) ----
    private static final String K_BEAM_ACTIVE_LOW = "intake.beamActiveLow";
    private static final String K_LOWER_REVERSED = "intake.lowerReversed";
    private static final String K_UPPER_REVERSED = "intake.upperReversed";
    private static final String K_LOWER_MIN_SPIN = "intake.lowerMinSpinPower";
    private static final String K_UPPER_MIN_SPIN = "intake.upperMinSpinPower";

    // ---- shooter (ShooterConfig) ----
    private static final String K_FLYWHEEL_KV = "shooter.flywheelKv";
    private static final String K_FLYWHEEL_KP = "shooter.flywheelKp";
    private static final String K_TURRET_REVERSED = "shooter.turretReversed";
    private static final String K_TURRET_MIN_POWER = "shooter.turretMinPower";

    // Ranges a saved value has to fall inside to be believed. Anything else keeps the compiled
    // default, which is why these are wider than the values the tuner would ever produce.
    private static final double KP_TRANSLATIONAL_MIN = 0.0005, KP_TRANSLATIONAL_MAX = 0.0200;
    private static final double KP_HEADING_MIN = 0.20, KP_HEADING_MAX = 4.00;
    private static final double MIN_HOLD_POWER_MIN = 0.0, MIN_HOLD_POWER_MAX = 0.20;
    private static final double HOLD_POSITION_DEADBAND_MIN = 2.0, HOLD_POSITION_DEADBAND_MAX = 40.0;
    private static final double HOLD_HEADING_DEADBAND_MIN = 0.0, HOLD_HEADING_DEADBAND_MAX = Math.toRadians(8.0);
    private static final double JOYSTICK_ENGAGE_MIN = 0.02, JOYSTICK_ENGAGE_MAX = 0.30;
    private static final double JOYSTICK_RELEASE_MIN = 0.005, JOYSTICK_RELEASE_MAX = 0.30;
    private static final double ROLLER_MIN_SPIN_MIN = 0.0, ROLLER_MIN_SPIN_MAX = 1.0;
    private static final double FLYWHEEL_KV_MIN = 0.0, FLYWHEEL_KV_MAX = 0.0500;
    private static final double FLYWHEEL_KP_MIN = 0.0, FLYWHEEL_KP_MAX = 0.0200;
    private static final double TURRET_MIN_POWER_MIN = 0.0, TURRET_MIN_POWER_MAX = 0.50;

    private TuneStore() {
    }

    // ------------------------------------------------------------------
    // Drive
    // ------------------------------------------------------------------

    /** @return true if the drive is running saved values rather than the compiled defaults. */
    static boolean loadDrive(Context context) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        DriveConfig.kpTranslational = readDouble(prefs, K_KP_TRANSLATIONAL,
                DriveConfig.kpTranslational, KP_TRANSLATIONAL_MIN, KP_TRANSLATIONAL_MAX);
        DriveConfig.kpHeading = readDouble(prefs, K_KP_HEADING,
                DriveConfig.kpHeading, KP_HEADING_MIN, KP_HEADING_MAX);
        DriveConfig.minHoldPower = readDouble(prefs, K_MIN_HOLD_POWER,
                DriveConfig.minHoldPower, MIN_HOLD_POWER_MIN, MIN_HOLD_POWER_MAX);
        DriveConfig.holdPositionDeadbandMm = readDouble(prefs, K_HOLD_POSITION_DEADBAND,
                DriveConfig.holdPositionDeadbandMm,
                HOLD_POSITION_DEADBAND_MIN, HOLD_POSITION_DEADBAND_MAX);
        DriveConfig.holdHeadingDeadbandRad = readDouble(prefs, K_HOLD_HEADING_DEADBAND,
                DriveConfig.holdHeadingDeadbandRad,
                HOLD_HEADING_DEADBAND_MIN, HOLD_HEADING_DEADBAND_MAX);
        DriveConfig.joystickEngageDeadband = readDouble(prefs, K_JOYSTICK_ENGAGE,
                DriveConfig.joystickEngageDeadband, JOYSTICK_ENGAGE_MIN, JOYSTICK_ENGAGE_MAX);
        DriveConfig.joystickReleaseDeadband = readDouble(prefs, K_JOYSTICK_RELEASE,
                DriveConfig.joystickReleaseDeadband, JOYSTICK_RELEASE_MIN, JOYSTICK_RELEASE_MAX);
        DriveConfig.xPodForward = prefs.getBoolean(K_X_POD_FORWARD, DriveConfig.xPodForward);
        DriveConfig.yPodForward = prefs.getBoolean(K_Y_POD_FORWARD, DriveConfig.yPodForward);

        // A release band at or above the engage band would make the input latch stick on.
        if (DriveConfig.joystickReleaseDeadband >= DriveConfig.joystickEngageDeadband) {
            DriveConfig.joystickReleaseDeadband = DriveConfig.joystickEngageDeadband * 0.5;
        }
        return prefs.contains(K_KP_TRANSLATIONAL);
    }

    /** Saves the values the tuner may change. maxHoldPower is a safety cap and is never stored. */
    static boolean saveDrive(Context context) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        return prefs.edit()
                .putFloat(K_KP_TRANSLATIONAL, (float) DriveConfig.kpTranslational)
                .putFloat(K_KP_HEADING, (float) DriveConfig.kpHeading)
                .putFloat(K_MIN_HOLD_POWER, (float) DriveConfig.minHoldPower)
                .putFloat(K_HOLD_POSITION_DEADBAND, (float) DriveConfig.holdPositionDeadbandMm)
                .putFloat(K_HOLD_HEADING_DEADBAND, (float) DriveConfig.holdHeadingDeadbandRad)
                .putFloat(K_JOYSTICK_ENGAGE, (float) DriveConfig.joystickEngageDeadband)
                .putFloat(K_JOYSTICK_RELEASE, (float) DriveConfig.joystickReleaseDeadband)
                .putBoolean(K_X_POD_FORWARD, DriveConfig.xPodForward)
                .putBoolean(K_Y_POD_FORWARD, DriveConfig.yPodForward)
                .commit();
    }

    // ------------------------------------------------------------------
    // Intake
    // ------------------------------------------------------------------

    static boolean loadIntake(Context context) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        IntakeConfig.beamActiveLow = prefs.getBoolean(K_BEAM_ACTIVE_LOW, IntakeConfig.beamActiveLow);
        IntakeConfig.lowerReversed = prefs.getBoolean(K_LOWER_REVERSED, IntakeConfig.lowerReversed);
        IntakeConfig.upperReversed = prefs.getBoolean(K_UPPER_REVERSED, IntakeConfig.upperReversed);
        return prefs.contains(K_BEAM_ACTIVE_LOW);
    }

    /** Directed saves: the beam polarity and both roller directions are the measured values. */
    static boolean saveIntake(Context context) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        return prefs.edit()
                .putBoolean(K_BEAM_ACTIVE_LOW, IntakeConfig.beamActiveLow)
                .putBoolean(K_LOWER_REVERSED, IntakeConfig.lowerReversed)
                .putBoolean(K_UPPER_REVERSED, IntakeConfig.upperReversed)
                .commit();
    }

    static double loadRollerMinSpin(Context context, boolean lower) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return -1;
        }
        return readDouble(prefs, lower ? K_LOWER_MIN_SPIN : K_UPPER_MIN_SPIN, -1,
                ROLLER_MIN_SPIN_MIN, ROLLER_MIN_SPIN_MAX);
    }

    static boolean saveRollerMinSpin(Context context, double lower, double upper) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        SharedPreferences.Editor editor = prefs.edit();
        if (lower >= 0) {
            editor.putFloat(K_LOWER_MIN_SPIN, (float) lower);
        }
        if (upper >= 0) {
            editor.putFloat(K_UPPER_MIN_SPIN, (float) upper);
        }
        return editor.commit();
    }

    // ------------------------------------------------------------------
    // Shooter
    // ------------------------------------------------------------------

    static boolean loadShooter(Context context) {
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        ShooterConfig.flywheelKv = readDouble(prefs, K_FLYWHEEL_KV,
                ShooterConfig.flywheelKv, FLYWHEEL_KV_MIN, FLYWHEEL_KV_MAX);
        ShooterConfig.flywheelKp = readDouble(prefs, K_FLYWHEEL_KP,
                ShooterConfig.flywheelKp, FLYWHEEL_KP_MIN, FLYWHEEL_KP_MAX);
        ShooterConfig.turretMinPower = readDouble(prefs, K_TURRET_MIN_POWER,
                ShooterConfig.turretMinPower, TURRET_MIN_POWER_MIN, TURRET_MIN_POWER_MAX);
        ShooterConfig.turretReversed = prefs.getBoolean(K_TURRET_REVERSED,
                ShooterConfig.turretReversed);
        return prefs.contains(K_FLYWHEEL_KV);
    }

    /** Only the measured values: presets and the hood mapping stay in the source. */
    static boolean saveShooter() {
        Context context = org.firstinspires.ftc.robotcore.internal.system.AppUtil.getInstance()
                .getApplication();
        SharedPreferences prefs = prefs(context);
        if (prefs == null) {
            return false;
        }
        return prefs.edit()
                .putFloat(K_FLYWHEEL_KV, (float) ShooterConfig.flywheelKv)
                .putFloat(K_FLYWHEEL_KP, (float) ShooterConfig.flywheelKp)
                .putBoolean(K_TURRET_REVERSED, ShooterConfig.turretReversed)
                .putFloat(K_TURRET_MIN_POWER, (float) ShooterConfig.turretMinPower)
                .commit();
    }

    // ------------------------------------------------------------------
    // Plumbing
    // ------------------------------------------------------------------

    private static SharedPreferences prefs(Context context) {
        if (context == null) {
            return null;   // no app context: run on the compiled defaults
        }
        try {
            return context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        } catch (RuntimeException e) {
            return null;   // storage unavailable: run on the compiled defaults
        }
    }

    private static double readDouble(SharedPreferences prefs, String key, double fallback,
                                     double min, double max) {
        if (!prefs.contains(key)) {
            return fallback;
        }
        double value = prefs.getFloat(key, (float) fallback);
        if (Double.isNaN(value) || value < min || value > max) {
            return fallback;
        }
        return value;
    }
}
