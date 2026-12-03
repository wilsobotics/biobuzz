package org.firstinspires.ftc.teamcode;

/**
 * PID + velocity feedforward.
 *
 * Two things the merged version got wrong, both of which made a tuned flywheel worse than an
 * untuned one:
 * <ul>
 *   <li>{@link #output} passed the <em>measured</em> state into the feedforward, so kV pushed in the
 *       wrong direction. Feedforward belongs on the target.</li>
 *   <li>The derivative divided by the elapsed time unconditionally; two calls in the same
 *       millisecond produced a division by zero and a NaN output.</li>
 * </ul>
 * Gains are settable so the dashboard and the AutoTuner can change them without constructing a new
 * controller, and the integral is reset whenever the target changes so a stale windup from one
 * target does not kick the next one.
 */
public class PIDf {
    private double kP, kI, kD, kV, kA, kS;
    private double maxI = 0;

    private double integral;
    private double previousError;
    private double previousTime = -1;
    private double previousTarget = Double.NaN;

    public PIDf() {
        this(0, 0, 0, 0, 0, 0);
    }

    public PIDf(double p, double i, double d, double v, double a, double s) {
        setGains(p, i, d, v, a, s);
    }

    public void setGains(double p, double i, double d, double v, double a, double s) {
        kP = p;
        kI = i;
        kD = d;
        kV = v;
        kA = a;
        kS = s;
    }

    /** Clamps |integral|. Zero disables integration entirely (the safe default). */
    public void setMaxI(double max) {
        maxI = Math.abs(max);
    }

    public void reset() {
        integral = 0;
        previousError = 0;
        previousTime = -1;
        previousTarget = Double.NaN;
    }

    /** PID + feedforward for a state that should reach {@code target}. */
    public double output(double current, double target) {
        long nowNs = System.nanoTime();
        double now = nowNs / 1e9;

        if (Double.isNaN(previousTarget) || Math.abs(target - previousTarget) > 1e-9) {
            integral = 0;                 // new target: no windup carried over
            previousError = target - current;
            previousTarget = target;
        }

        double dt = previousTime < 0 ? 0 : now - previousTime;
        if (dt <= 1e-6) {
            dt = 0;                       // same millisecond: no derivative, no integration
        }

        double error = target - current;
        double p = kP * error;

        if (dt > 0 && maxI > 0) {
            integral += kI * error * dt;
            integral = Math.max(-maxI, Math.min(maxI, integral));
        }

        double d = dt > 0 ? kD * (error - previousError) / dt : 0;

        previousError = error;
        previousTime = now;

        return p + integral + d + feedforward(target);
    }

    /** kV * speed + kA * acceleration + kS. The loop targets a speed, so acceleration is 0. */
    public double feedforward(double target) {
        return kV * target + kS;
    }

    public double getIntegral() {
        return integral;
    }
}
