package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static double FLYWHEEL_KP = -0.003;
    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 0.0;
    public static double FLYWHEEL_KS = -0.13;
    public static double FLYWHEEL_KV = -0.00043;
    public static double FLYWHEEL_PID_LOOP_TIME = 50.0;
    public static double FLYWHEEL_KS_DEADBAND = 0.0;
    public static double FLYWHEEL_MAX_I = 0.0;
    public static double FLYWHEEL_ERROR_THRESHOLD = 50;

    public static double TURRET_KP = 0.00013;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.013;
    public static double TURRET_KS = 0.0;
    public static double TURRET_KV = 0.075;
    public static double TURRET_PID_LOOP_TIME = 10.0;
    public static double TURRET_KS_DEADBAND = 0.0;
    public static double TURRET_MAX_TICKS = 5000;
    public static double TURRET_MIN_TICKS = -5000;
    public static double TURRET_TICKS_PER_RADIAN = -2678.25938235;
    public static double TURRET_MAX_I = 0.0;
    public static double TURRET_ERROR_THRESHOLD = 75;

    public static double FLOWER_TURRET_POS = 0.0;
    public static double FLOWER_FLYWHEEL_VELOCITY = 700;
    public static double FLOWER_HOOD_ANGLE = Math.toRadians(20);

    public static double FAILSAFE_TURRET_POS = 0.0;
    public static double FAILSAFE_FLYWHEEL_VELOCITY = -1000;
    public static double FAILSAFE_HOOD_ANGLE = Math.toRadians(75);

    public static double HOOD_UPPER_ANGLE = Math.toRadians(80);
    public static double HOOD_UPPER_POS = 0.26;
    public static double HOOD_LOWER_ANGLE = Math.toRadians(67);
    public static double HOOD_LOWER_POS = 0.81;

    public static double MAX_DISTANCE_TO_SHOOT = 72;
    public static double MAX_ANGLE_TO_SHOOT = Math.toRadians(45);

    public static double SHOOTER_Z = 14;
    public static double CELL_Z = 59.55;

    public static double OPTIMAL_ENTRANCE_ANGLE = Math.toRadians(-30);

    public static double NORMAL_BATTERY_VOLTAGE = 12.5;


}
