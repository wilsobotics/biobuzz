package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;

/** Tunables for the follower-free test OpModes (Ball Tracking Test, Weaver Plan Test). */
@Config("PerceptionTests")
public final class PerceptionTestConfig {
    private PerceptionTestConfig() {
    }

    /**
     * Where the robot is put down at init, in the Pedro frame (inches, heading in degrees).
     * Default: the start of the drivetrain team's red auto path (.pp file, 2 Dec 2026).
     */
    public static double START_X = 83.4;
    public static double START_Y = 132.9;
    public static double START_HEADING_DEG = 90;

    /**
     * Pinpoint, read directly by our test OpModes. Keep these equal to the drivetrain's values.
     * The offsets are the SDK sample's (-84 / -168 mm) until the pods are measured.
     */
    public static String PINPOINT_NAME = "odo";
    public static double POD_OFFSET_X_MM = -84.0;
    public static double POD_OFFSET_Y_MM = -168.0;
    public static boolean X_POD_REVERSED = false;
    public static boolean Y_POD_REVERSED = false;

    /** Weaver Plan Test: false = the robot stays at the start pose (no Pinpoint needed). */
    public static boolean USE_PINPOINT = true;

    /**
     * Weaver Plan Test demo balls (pollen), Pedro "x,y;x,y;...". Default: a spill around the
     * HIVE on the red side, as after a TIP, including two balls close to an A-frame base and one by
     * the red wall (reached by the front-intake touch pose). Source DEMO only.
     */
    public static String DEMO_BALLS = "112,62;116,80;102,72;100,110;139,30";
}
