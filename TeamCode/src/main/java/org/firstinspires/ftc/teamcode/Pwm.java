package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

public class Pwm {
    double period;
    double basePower;
    double powerDeadband;
    double previousTime = 0;
    boolean on = false;
    ElapsedTime time;
    public Pwm(double period, double basePower, double powerDeadband) {
        this.period = period;
        this.basePower = basePower;
        this.powerDeadband = powerDeadband;
        time = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    }

    public void config(double period, double basePower, double powerDeadband) {
        this.period = period;
        this.basePower = basePower;
        this.powerDeadband = powerDeadband;
    }

    public double update(double power) {
        double currentTime = time.time();
        double dt = currentTime - previousTime;

        if (period > 0 && Math.abs(power) < basePower && Math.abs(power) > powerDeadband) {
            double timeThreshold;
            if (on) {
                timeThreshold = period * Math.abs(power)/basePower;
            } else {
                timeThreshold = period - (period * Math.abs(power)/basePower);
            }
            if (dt > timeThreshold) {
                on = !on;
                double overshoot = Math.min(dt - timeThreshold, period);
                previousTime = currentTime - overshoot;
            }
            if (on) {
                return Math.signum(power) * basePower;
            } else {
                return 0;
            }
        } else {
            previousTime = currentTime;
            on = false;
            return power;
        }
    }
}
