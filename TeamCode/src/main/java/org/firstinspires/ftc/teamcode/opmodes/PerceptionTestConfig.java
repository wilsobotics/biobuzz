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

    /** Weaver Plan Test: false = the robot stays at the start pose (no Pinpoint needed). */
    public static boolean USE_PINPOINT = true;

    /**
     * Weaver Plan Test demo balls (pollen), Pedro "x,y;x,y;...". Default: a spill around the
     * HIVE on the red side, as after a TIP, 11+ in from the A-frame bases: Weaver cannot plan to a
     * ball closer to an obstacle than the robot half-width + clearance. Source DEMO only.
     */
    public static String DEMO_BALLS = "112,62;116,80;108,40;100,110;80,72";
}
