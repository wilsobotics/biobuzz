package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PIDf {
    ElapsedTime time = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    public double previous_error, i, max_i, previous_output;
    double current_error = 0;
    double kP, kI, kD, kS, kV, kS_deadband;
    double loopTime, previous_time;
    boolean velocityController;

    public void setConstants(double P, double I, double D, double S, double V, boolean velocityController, double loopTime, double kS_deadband) {
        kP = P;
        kI = I;
        kD = D;
        kS = S;
        kV = V;
        this.loopTime = loopTime;
        this.velocityController = velocityController;
        this.kS_deadband = kS_deadband;
        reset();
        max_i = 0;
    }

    public double PID(double current_state, double desired_state) {
        double current_time = time.time();
        double change_time = current_time - previous_time;
        if (change_time > loopTime) {
            current_error = desired_state - current_state;

            double p = kP * current_error;

            i += kI * (current_error * (current_time - previous_time));

            if (i > max_i) {
                i = max_i;
            }
            if (i < -max_i) {
                i = -max_i;
            }

            double d = kD * (current_error - previous_error) / (current_time - previous_time);
            previous_error = current_error;
            previous_time = current_time;
            return p + i + d;
        } else {
            return previous_output;
        }
    }

    public double FF(double desired_state) {
        double v;
        double s;
        if (Math.abs(current_error) < kS_deadband) {
            s = 0;
        } else {
            s = Math.signum(current_error) * kS;
        }
        if (velocityController) {
            v = desired_state * kV;
            s = 0;
        } else {
            v = 0;
        }

        return s + v;
    }

    public double output(double current_state, double desired_state) {
        previous_output = PID(current_state, desired_state) + FF(desired_state);
        return previous_output;
    }

    public void reset() {
        time.reset();
        current_error = 0;
        i = 0;
        previous_error = 0;
        previous_time = time.time();
        previous_output = 0;
    }
}
