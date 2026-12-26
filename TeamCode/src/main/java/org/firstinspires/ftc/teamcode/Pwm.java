package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

public class Pwm {
    double period;
    double basePower;
    double previousTime = 0;
    boolean on = false;
    ElapsedTime time;
    public Pwm(double period, double basePower) {
        this.period = period;
        this.basePower = basePower;
        time = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    }

    public void config(double period, double basePower) {
        this.period = period;
        this.basePower = basePower;
    }

    public double update(double power) {
        double currentTime = time.time();
        double dt = currentTime - previousTime;

        if (period > 0 && Math.abs(power) < basePower && Math.abs(power) > 1e-3) {
            double timeThreshold;
            if (on) {
                timeThreshold = period * Math.abs(power)/basePower;
            } else {
                timeThreshold = period - (period * Math.abs(power)/basePower);
            }
            if (dt > timeThreshold) {
                on = !on;
                previousTime = currentTime;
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
