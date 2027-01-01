package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.nio.charset.CharacterCodingException;

public class PIDf {
    ElapsedTime time = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    public double lastTimeMeasuredVoltage, lastVoltage;
    public double previous_error, i, max_i, previous_PID_output;
    double current_error = 0;
    double kP, kI, kD, kS, kV, kS_deadband;
    double loopTime, previous_time, previous_state;
    boolean firstRun = false;
    double max_dt = 100;
    VoltageSensor voltageSensor;
    public PIDf(HardwareMap hardwareMap, double P, double I, double D, double S, double V, boolean velocityController, double loopTime, double kS_deadband, double max_i) {
        setConstants(P,I,D,S,V,loopTime,kS_deadband, max_i);
        reset();
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        lastTimeMeasuredVoltage = time.time();
        lastVoltage = 0.0;
    }
    public void setConstants(double P, double I, double D, double S, double V, double loopTime, double kS_deadband, double max_i) {
        kP = P;
        kI = I;
        kD = D;
        kS = S;
        kV = V;
        this.loopTime = loopTime;
        this.kS_deadband = kS_deadband;
        this.max_i = max_i;
    }

    public double PID(double current_state, double desired_state) {
        double current_time = time.time();
        double dt = Math.min(max_dt, current_time - previous_time);
        if (dt > loopTime) {
            current_error = desired_state - current_state;

            double p = kP * current_error;

            i += kI * (current_error * dt);
            if (kI == 0) {
                i = 0;
            }

            if (i > max_i) {
                i = max_i;
            }
            if (i < -max_i) {
                i = -max_i;
            }
            double d;
            if (firstRun) {
                d = 0;
                firstRun = false;
            } else {
                d = -kD * (current_state - previous_state) / dt;
            }
            previous_error = current_error;
            previous_time = current_time;
            previous_state = current_state;
            return p + i + d;
        } else {
            return previous_PID_output;
        }
    }

    public double FF(double desired_state, double desired_velocity) {
        double v;
        double s;
        if (Math.abs(current_error) < kS_deadband) {
            s = 0;
        } else {
            s = Math.signum(current_error) * kS;
        }
        v = desired_velocity * kV;


        return s + v;
    }

    public double voltage() {
        double current_time = time.time();
        if (current_time-lastTimeMeasuredVoltage > 100 || lastVoltage == 0) {
            double voltage = voltageSensor.getVoltage();
            lastVoltage = voltage;
            lastTimeMeasuredVoltage = current_time;
            return voltage;
        } else {
            return lastVoltage;
        }
    }


    public double output(double current_state, double desired_state, double desired_velocity) {
        previous_PID_output = PID(current_state, desired_state);
        return (previous_PID_output + FF(desired_state, desired_velocity)) * ShooterConstants.NORMAL_BATTERY_VOLTAGE / voltage();
    }

    public void reset() {
        time.reset();
        current_error = 0;
        i = 0;
        previous_error = 0;
        previous_state = 0;
        previous_time = time.time();
        previous_PID_output = 0;
        firstRun = true;
    }
}
