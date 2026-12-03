package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;

/** Every auto tunable. Editable live from FTC Dashboard; read at point of use. */
@Config("Auto")
public final class AutoConfig {
    private AutoConfig() {
    }

    // match
    public static double AUTO_LENGTH_SEC = 30.0;
    /** Whatever is running is dropped this long before the end and the robot parks. */
    public static double PARK_RESERVE_SEC = 3.5;

    // shooting (no shoot-on-the-move: the robot always stops to shoot)
    /** Kept as a switch for later. The auto only shoots from a standstill while it is false. */
    public static boolean USE_SOTM = false;
    /** Shoot anyway if the flywheel/turret are not ready by then. */
    public static long SPINUP_TIMEOUT_MS = 1500;
    /** Door open + rollers pushing: long enough for 4 balls to leave. */
    public static long FEED_MS = 1200;
    public static double FLYWHEEL_TOL_TICKS_PER_SEC = 40;
    public static double TURRET_TOL_DEG = 3;
    /**
     * Shot table by distance from the turret to the up CELL (inches): DIST, flywheel velocity
     * (ticks/s), hood angle (deg). Linear between rows, clamped at the ends. PLACEHOLDERS: fill in
     * from the shooter team's tuning.
     */
    public static String SHOT_TABLE = "24,900,12;48,1100,16;72,1300,20;96,1500,24";
    /** Flywheel speed between shots (0 = off). Keeps spin-up short. */
    public static double IDLE_FLYWHEEL_TICKS_PER_SEC = 600;

    // turret (robot adapter; replace with the shooter team's loop when it is tuned)
    /** Turret encoder ticks per radian of turret yaw. PLACEHOLDER (Shooter.TURRET_RADIANS_TO_TICKS is 1). */
    public static double TURRET_TICKS_PER_RAD = 1.0;
    public static double TURRET_LIMIT_TICKS = 5000;
    public static double TURRET_KP = 0.002;
    public static double TURRET_MAX_POWER = 0.8;

    // intake legs
    /** Extra time at a FLOWER after arriving, unless the intake is full first. */
    public static long FLOWER_INTAKE_MS = 1500;
    public static long GARDEN_INTAKE_MS = 1000;

    // tip game (after the route, while time is left)
    /** Collect timeout per round. */
    public static double TIP_COLLECT_SEC = 5.0;
    /** Shoot pose for the tip game, red, Pedro inches/deg (the route's last shot spot). */
    public static double TIP_SHOT_X = 82.2, TIP_SHOT_Y = 120.7, TIP_SHOT_HEADING_DEG = 90;
    /** Rounds with no ball before the tip game gives up and parks early. */
    public static int TIP_EMPTY_ROUNDS = 2;
}
