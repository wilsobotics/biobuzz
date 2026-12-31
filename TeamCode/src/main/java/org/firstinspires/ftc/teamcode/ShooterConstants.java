package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.ftccommon.configuration.EditPortListActivity;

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

    public static double TURRET_KP = 0.00008;
    public static double TURRET_KI = 0.0000;
    public static double TURRET_KD = 0.0;
    public static double TURRET_KS = 0.0;
    public static double TURRET_KV = 0.035;
    public static double TURRET_PID_LOOP_TIME = 10.0;
    public static double TURRET_KS_DEADBAND = 0.0;
    public static double TURRET_MAX_I = 0.03;

    public static double TURRET_MAX_TICKS = 7000;
    public static double TURRET_MIN_TICKS = -7000;
    public static double TURRET_TICKS_PER_RADIAN = -2678.25938235;
    public static double TURRET_ERROR_THRESHOLD = 75;

    public static double TURRET_PWM_PERIOD = 100;
    public static double TURRET_PWM_BASE_POWER = 0.075;
    public static double TURRET_PWM_POWER_DEADBAND = 0.01;

    public static double TURRET_OFFSET_POSITIVE = -0.01;
    public static double TURRET_OFFSET_NEGATIVE = 0.0;

    public static double TURRET_MINOR_PIDF_THRESHOLD = 2500;
    public static double TURRET_MINOR_KP = 0.00007;
    public static double TURRET_MINOR_KI = 0.0;
    public static double TURRET_MINOR_KD = 0.005;
    public static double TURRET_MINOR_KS = 0.0;
    public static double TURRET_MINOR_KV = 0.038;
    public static double TURRET_MINOR_PID_LOOP_TIME = 10.0;
    public static double TURRET_MINOR_KS_DEADBAND = 0.0;
    public static double TURRET_MINOR_MAX_I = 0.03;

    public static double FLOWER_TURRET_POS = 0.0;
    public static double FLOWER_FLYWHEEL_VELOCITY = 700;
    public static double FLOWER_HOOD_ANGLE = Math.toRadians(20);

    public static double FAILSAFE_TURRET_POS = 0.0;
    public static double FAILSAFE_FLYWHEEL_VELOCITY = -800;
    public static double FAILSAFE_HOOD_ANGLE = Math.toRadians(75);

    public static double HOOD_UPPER_ANGLE = Math.toRadians(72.5);
    public static double HOOD_UPPER_POS = 0.05;
    public static double HOOD_LOWER_ANGLE = Math.toRadians(62.5);
    public static double HOOD_LOWER_POS = 0.53;

    public static double MAX_DISTANCE_TO_SHOOT = 72;
    public static double MAX_ANGLE_TO_SHOOT = Math.toRadians(45);

    public static double SHOOTER_Z = 15;
    public static double CELL_Z = 59.55;

    public static double OPTIMAL_ENTRANCE_ANGLE = Math.toRadians(-30);

    public static double NORMAL_BATTERY_VOLTAGE = 12.5;

    public static double RPM_V = -4.7405;
    public static double RPM_C = 845;
    public static double RPM_THETA = -745.78;

    public static double DISTANCE_TO_RPM = 1.0;
    public static double DISTANCE_TO_RPM_C = 0.0;

    public static double DISTANCE_TO_PITCH = 1.0;
    public static double RPM_TO_PITCH = 1.0;
    public static double PITCH_C = 0.0;


}
