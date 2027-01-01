package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every intake setting, exposed to the Slothboard (the Dairy fork of FTC Dashboard) as live
 * configuration variables.
 *
 * Static fields on a @Config class are the contract: the dashboard writes the field, the intake
 * reads it on its next periodic(). The AutoTuner measures beam polarity and both roller
 * directions and writes them back here, so what the dashboard shows is what the robot is using.
 *
 * The powers and times below are the values the robot ships with. The AutoTuner cannot measure
 * them - they depend on how your robot feeds and on game strategy - so they stay human choices,
 * which is exactly what the dashboard is for.
 *
 * HOW TO TUNE LIVE:
 *   1. Robot on, laptop on the Control Hub Wi-Fi, open http://192.168.43.1:8080/dash
 *   2. Start your TeleOp (the intake only moves while an OpMode is running).
 *   3. Configuration panel -> IntakeConfig -> change a value -> press Enter. Powers and door positions apply on the next intake command.
 *   4. Dashboard changes are LOST on restart. Copy the numbers you like into this file and redeploy.
 *
 * Each setting below says "IF <this happens> -> <change this>".
 */
@Config
public class IntakeConfig {
    // =====================================================================
    // ROLLER POWERS (-1.0 to 1.0) - plain motor power, except the shoot ones (see below).
    // =====================================================================

    // Speed while collecting balls.
    //   IF balls bounce off / don't get pulled in  -> RAISE it (max 1.0)
    //   IF balls get flung around or jam           -> LOWER it
    public static double lowerIntakePower = 0.9;
    public static double upperIntakePower = 0.9;
    // Only TeleOpController uses this one (it sets the motors directly). Delete it once TeleOp calls setState().
    public static double intakePower = 0.9;

    // Slow hold once the robot is full.
    //   IF balls get squished or the rollers jam   -> LOWER it
    //   IF held balls slide back out               -> RAISE it a little
    public static double lowerFullPower = 0.2;
    public static double upperFullPower = 0.2;

    // Speed when spitting everything out (reverse button). Must be negative.
    //   IF balls don't come out                    -> make it MORE negative (toward -1.0)
    //   IF balls shoot out too hard                -> make it LESS negative (toward 0)
    public static double lowerReversePower = -0.9;
    public static double upperReversePower = -0.9;

    // Lower roller backwards to spit out an extra (5th) ball. Must be negative.
    //   IF the extra ball doesn't leave            -> make it MORE negative, or raise ejectTimeSeconds
    //   IF it also kicks out a ball you wanted     -> make it LESS negative
    public static double ejectPower = -1.0;

    // Speed when feeding balls into the flywheel: fraction of each roller's MaxVelocity, held by the PIDF.
    //   IF shots are inconsistent / balls hit the flywheel too fast -> LOWER it
    //   IF balls stall before reaching the flywheel                 -> RAISE it (max about 0.9)
    // Keep it below 1.0: the PIDF needs spare power to speed back up when a ball slows the roller.
    public static double lowerShootPower = 0.85;
    public static double upperShootPower = 0.85;

    // =====================================================================
    // VELOCITY PIDF, only used while shooting (uses PIDf.java) - needs an encoder cable on BOTH roller motors.
    // Each roller has its own numbers. Tune one roller at a time: MaxVelocity, then KV, then KP.
    // All of these are starting guesses. Don't copy the flywheel's numbers.
    //
    // MaxVelocity: that roller's top speed in ticks/s at full power.
    // KV: main guess, power for each 1 tick/s of speed. Start at 1 / MaxVelocity.
    //   IF the roller always runs too slow -> RAISE it, too fast -> LOWER it
    // KP: extra power for each 1 tick/s the roller is off target.
    //   IF it is slow to recover after a ball hits it       -> RAISE it
    //   IF it buzzes or its speed jumps up and down         -> LOWER it
    // KI, KD: usually stay 0. KI is per millisecond, so use tiny numbers (about 0.0000005).
    // KS: fixed push against friction.
    // =====================================================================

    // ---- lower roller ----
    public static double lowerMaxVelocity = 2350;
    public static double lowerKV = 0.00042;
    public static double lowerKP = 0.0003;
    public static double lowerKI = 0;
    public static double lowerKD = 0.013;
    public static double lowerKS = 0.02;

    // ---- upper roller ----
    public static double upperMaxVelocity = 1750;
    public static double upperKV = 0.000595;
    public static double upperKP = 0.00001;
    public static double upperKI = 0;
    public static double upperKD = 0.001;
    public static double upperKS = 0.025;

    // ---- shared by both ----
    public static double maxI = 0.1;         // most power KI is allowed to add
    public static double kSDeadband = 50;    // KS switches off within this many ticks/s of the target
    public static double pidLoopTime = 20;   // milliseconds between PID updates

    // =====================================================================
    // DOOR SERVO POSITIONS (0.0 to 1.0)
    // =====================================================================

    // Position that lets balls into the flywheel (used only while shooting).
    //   IF balls get stuck on the door while shooting -> move it further from doorClosed
    public static double doorOpen = 0.1;

    // Position that blocks the flywheel.
    //   IF balls leak into the flywheel while intaking -> move it further from doorOpen
    //   IF the servo buzzes/strains when closed        -> move it slightly toward doorOpen
    public static double doorClosed = 0.35;

    // =====================================================================
    // FLOWER INTAKE PIVOT SERVO POSITIONS (0.0 to 1.0)
    // Down whenever the intake is doing anything, up only when it's stopped.
    // =====================================================================

    // Stowed position (intake stopped).
    //   IF it sticks out of the robot when stopped -> move it further from pivotDown
    //   IF the servo buzzes/strains when up        -> move it slightly toward pivotDown
    public static double pivotUp = 0.05;

    // Collecting position. Must NOT be all the way down - fully down, it doesn't grab balls.
    // Start a bit above the floor and change it in small steps (about 0.02).
    //   IF it doesn't reach the balls               -> move it toward the floor (small steps)
    //   IF it scrapes the floor / doesn't grab      -> move it away from the floor
    //   IF the pivot swings the WRONG WAY           -> swap the pivotUp and pivotDown numbers
    public static double pivotDown = 0.45;

    // =====================================================================
    // COUNTING / TIMING
    // =====================================================================

    // How many balls the robot can hold. The intake goes FULL at this many.
    //   IF the robot can physically hold a different number -> set it to that number
    public static int maxBalls = 4;

    // Minimum time between two counted balls.
    //   IF one ball counts twice (holes in the balls)      -> RAISE it
    //   IF two balls close together only count as one      -> LOWER it
    public static double countCooldownSeconds = 0.2;

    // How long to spit out an extra ball before going back to holding.
    //   IF the extra ball doesn't fully leave              -> RAISE it
    //   IF it keeps spitting for too long                  -> LOWER it
    public static double ejectTimeSeconds = 0.5;

    // =====================================================================
    // HARDWARE BEHAVIOUR - measured by AutoTuner phase 7.
    // Run the AutoTuner instead of changing these by hand when you can.
    // =====================================================================

    // Most beam-break sensors read LOW when blocked.
    //   IF the ball count goes up with NO ball there, or never goes up -> flip true/false
    public static boolean beamActiveLow = true;

    //   IF the lower roller spins the wrong way (pushes balls out while intaking) -> flip true/false
    public static boolean lowerReversed = false;

    //   IF the upper roller spins the wrong way -> flip true/false
    public static boolean upperReversed = false;
}