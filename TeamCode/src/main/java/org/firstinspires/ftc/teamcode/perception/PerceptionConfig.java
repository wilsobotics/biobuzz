package org.firstinspires.ftc.teamcode.perception;

import com.acmerobotics.dashboard.config.Config;

/** Every perception tunable. Editable live from FTC Dashboard; read at point of use. */
@Config("Perception")
public final class PerceptionConfig {
    private PerceptionConfig() {
    }

    // wiring
    public static String LIMELIGHT_NAME = "limelight";
    public static String TILT_SERVO_NAME = "camTilt";   // "" = fixed mount
    public static int GOAL_PIPELINE = 0;                 // AprilTag (fiducial) pipeline
    /** Ball pipelines, e.g. "1:NEURAL" or "1:COLOUR:POLLEN,2:COLOUR:RED_NECTAR,3:COLOUR:BLUE_NECTAR". */
    // Team Limelight (20 Nov 2026): slot 3 = shipped Hive Vision SSD, the most reliable model so far.
    public static String BALL_PIPELINES = "3:NEURAL";
    public static double TILT_BALL_POS = 0.04;           // measured on the prelim bench 7 Dec 2026 (0.5 looked at the ceiling)
    public static double TILT_GOAL_POS = 0.5;

    // timing
    // A pipeline switch on the 3A measured 226-309 ms (median ~280, prelim bench 20 Nov 2026).
    public static long MODE_SETTLE_MS = 350;             // servo move + pipeline switch
    public static long PIPELINE_SETTLE_MS = 320;         // pipeline switch only (colour cycling)
    public static long MAX_STALENESS_MS = 150;
    /** Re-send the pipeline switch this often while results still come from the wrong pipeline. */
    public static long PIPELINE_RETRY_MS = 1000;
    public static long POSE_HISTORY_MS = 500;
    /** Max wait for a pose newer than a frame's capture time before using the newest pose anyway. */
    public static long POSE_WAIT_MAX_MS = 100;

    // mount: lens position from the robot centre, measured on the robot 3 Dec 2026 with the turret
    // at 0 deg (17 cm forward, 19.5 cm from the left edge of the 15 in frame, 30 cm up). The camera
    // swings with the turret, so these hold only at TURRET_BALL_YAW_DEG = 0; re-measure if that changes.
    public static double CAM_FORWARD_IN = 6.69;
    public static double CAM_LEFT_IN = -0.18;            // 0.45 cm right of the centre line
    public static double CAM_HEIGHT_IN = 11.81;
    public static double BALL_PITCH_DOWN_DEG = 25.0;     // set from the prelim bench
    public static double TURRET_BALL_YAW_DEG = 0.0;      // 180 later for the dual intake
    public static double HFOV_DEG = 54.5;
    public static double VFOV_DEG = 42.0;

    // sighting quality
    /**
     * Pollen model (2 Dec 2026): the shipped Hive Vision SSD in slot 3 at 0.3. Prelim capture: 0 false
     * boxes, colours 100% right, pollen 0.86-1.00 to 72 in (0.05 at 96). RepLiteDet sees pollen further
     * but calls red nectar pollen and gave 1 false box per frame; d0 had duplicates and false hits.
     */
    public static double MIN_CONFIDENCE = 0.3;
    public static double GOOD_RANGE_IN = 48.0;
    public static double MAX_RANGE_IN = 120.0;
    public static double FAR_RANGE_FACTOR = 0.3;
    public static double EDGE_MARGIN_DEG = 4.0;
    public static double EDGE_FACTOR = 0.6;
    public static double ANGLE_SIGMA_DEG = 0.5;          // assumed angle noise -> position sigma
    public static double MIN_SIGMA_IN = 0.5;
    /** conf x range x edge factor. 0.25 lets a shipped-SSD 0.3 hit at <= 48 in (its scores run 0.3-0.6) be a target. */
    public static double TARGET_QUALITY = 0.25;
    public static double TARGET_SIGMA_IN = 2.0;
    public static double MAYBE_TWO_ASPECT = 1.6;
    /**
     * Open play: a box more than this many times the size a floor ball would have at its projected
     * range is off the floor (held in a robot, on a structure) and is dropped. 0 turns the check off.
     * 1.6 catches balls lifted about 4 in or more; refit from the prelim session data.
     */
    public static double MAX_SIZE_RATIO = 1.6;

    // data association
    public static double GATE_SIGMAS = 3.0;
    public static double MIN_GATE_IN = 1.5;
    public static double TIGHT_GATE_DIAMETERS = 0.8;
    public static int CONFIRM_FRAMES = 2;
    public static long CANDIDATE_TIMEOUT_MS = 500;
    public static long FORGET_MS = 4000;
    public static int MISS_FRAMES_TO_REMOVE = 2;
    public static double VIEW_REMOVE_RANGE_IN = 60.0;
    /** A confirmed map ball (any class) seen within this long can hide a farther ball behind it. */
    public static long OCCLUDER_RECENT_MS = 1000;
    /** A sighting may reset maybeTwo when its sigma <= this x the sharpest sigma that set the flag. */
    public static double SHAPE_SIGMA_SLACK = 1.25;

    // pickup bookkeeping
    public static double INTAKE_REACH_IN = 14.3;         // robot centre to intake mouth (CAD)
    public static double PICKUP_SEARCH_IN = 10.0;
}
