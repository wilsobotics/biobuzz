package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static double FLYWHEEL_KP = -0.003;
    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 0.0;
    public static double FLYWHEEL_KS = -0.14;
    public static double FLYWHEEL_KV = -0.00065;
    public static double FLYWHEEL_PID_LOOP_TIME = 50.0;
    public static double FLYWHEEL_KS_DEADBAND = 0.0;
    public static double FLYWHEEL_MAX_I = 0.0;
    public static double FLYWHEEL_ERROR_THRESHOLD = 50;

    public static double TURRET_KP = 0.000045;
    public static double TURRET_KI = 0.00000015;
    public static double TURRET_KD = 0.004;
    public static double TURRET_KS = 0.02;
    public static double TURRET_KV = 0.02;
    public static double TURRET_PID_LOOP_TIME = 10.0;
    public static double TURRET_KS_DEADBAND = 0.0;
    public static double TURRET_MAX_TICKS = 7000;
    public static double TURRET_MIN_TICKS = -7000;
    public static double TURRET_TICKS_PER_RADIAN = -2678.25938235;
    public static double TURRET_MAX_I = 0.02;
    public static double TURRET_ERROR_THRESHOLD = 75;

    public static double TURRET_PWM_PERIOD = 200;
    public static double TURRET_PWM_BASE_POWER = 0.1;

    public static double FLOWER_TURRET_POS = 0.0;
    public static double FLOWER_FLYWHEEL_VELOCITY = 700;
    public static double FLOWER_HOOD_ANGLE = Math.toRadians(20);

    public static double FAILSAFE_TURRET_POS = 0.0;
    public static double FAILSAFE_FLYWHEEL_VELOCITY = -800;
    public static double FAILSAFE_HOOD_ANGLE = Math.toRadians(75);

    public static double HOOD_UPPER_ANGLE = Math.toRadians(78);
    public static double HOOD_UPPER_POS = 0.17;
    public static double HOOD_LOWER_ANGLE = Math.toRadians(59);
    public static double HOOD_LOWER_POS = 0.6;

    public static double MAX_DISTANCE_TO_SHOOT = 72;
    public static double MAX_ANGLE_TO_SHOOT = Math.toRadians(45);

    public static double SHOOTER_Z = 15;
    public static double CELL_Z = 59.55;

    public static double OPTIMAL_ENTRANCE_ANGLE = Math.toRadians(-30);

    public static double NORMAL_BATTERY_VOLTAGE = 12.5;

    public static double VELOCITY_TO_RPM_M = -5.3641;
    public static double VELOCITY_TO_RPM_C = -100;


}
