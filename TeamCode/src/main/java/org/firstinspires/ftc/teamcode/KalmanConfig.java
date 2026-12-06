package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class KalmanConfig {
    public static double ODO_Q_X = 0.5;
    public static double ODO_Q_Y = 0.5;
    public static double ODO_Q_HEAD = 0.005;
    public static double APRIL_R_X = 1.0;
    public static double APRIL_R_Y = 1.0;
    public static double APRIL_R_HEAD = 0.01;
    public static double INIT_P_X = 4.0;
    public static double INIT_P_Y = 4.0;
    public static double INIT_P_HEAD = 0.04;
}
