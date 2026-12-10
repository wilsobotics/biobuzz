package org.firstinspires.ftc.teamcode;

public class Sotm {
    private static final double G = 386.08858;
    double xG;
    double yG;
    double zG;
    double xR;
    double yR;
    double zR;
    double vxR;
    double vyR;
    double vzR;
    double pitch = 0;
    double yaw = 0;
    double velocity = 0;

    public Sotm() {
        update(0, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    public double d() { return Math.hypot(xG - xR, yG - yR); }

    public double staticFieldV(double theta) {
        double d = d();
        return Math.sqrt((G*d*d) / (2*Math.cos(theta)*Math.cos(theta)*(- zG + zR + d*Math.tan(theta))));
    }

    public double staticFieldYaw() {return Math.atan2((yG - yR), (xG - xR));}

    public double dynamicShooterV(double theta) {
        double v = staticFieldV(theta);
        double yaw = staticFieldYaw();
        double xvComponent = v*Math.cos(theta)*Math.cos(yaw)-vxR;
        double yvComponent = v*Math.cos(theta)*Math.sin(yaw)-vyR;
        double zvComponent = v*Math.sin(theta)-vzR;
        return Math.sqrt( xvComponent*xvComponent + yvComponent*yvComponent + zvComponent*zvComponent );
    }

    public double dynamicShooterYaw(double theta) {
        double v = staticFieldV(theta);
        double yaw = staticFieldYaw();
        return Math.atan2(v*Math.cos(theta)*Math.sin(yaw) - vyR, v*Math.cos(theta)*Math.cos(yaw) - vxR);
    }

    public double staticFieldPitch() {
        return Math.atan(2*(zG - zR)/d() - Math.tan(ShooterConstants.OPTIMAL_ENTRANCE_ANGLE));
    }

    public double robotToFieldPitch(double theta) {
        double d = d();
        if (d <= 1e-6 || !Double.isFinite(theta)) {
            return Double.NaN;
        }
        double lo = Math.atan2(zG - zR, d) + 1e-6;
        double hi = Math.PI / 2 - 1e-6;
        if (lo >= hi) {
            return Double.NaN;
        }
        double fLo = dynamicShooterPitch(lo) - theta;
        double fHi = dynamicShooterPitch(hi) - theta;
        if (!Double.isFinite(fLo) || !Double.isFinite(fHi) || fLo * fHi > 0) {
            return Double.NaN;
        }
        for (int i = 0; i < 40; i++) {
            double mid = 0.5 * (lo + hi);
            double fMid = dynamicShooterPitch(mid) - theta;
            if (!Double.isFinite(fMid)) {
                return Double.NaN;
            }
            if (fLo * fMid <= 0) {
                hi = mid;
            } else {
                lo = mid;
                fLo = fMid;
            }
        }
        return 0.5 * (lo + hi);
    }



    public double dynamicShooterPitch(double theta) {
        double v = staticFieldV(theta);
        double yaw = staticFieldYaw();
        double xvComponent = v*Math.cos(theta)*Math.cos(yaw) - vxR;
        double yvComponent = v*Math.cos(theta)*Math.sin(yaw) - vyR;
        double zvComponent = v*Math.sin(theta) - vzR;
        return Math.atan2(zvComponent, Math.hypot(xvComponent, yvComponent));
    }

    public double yaw() {
        return yaw;
    }
    public double velocity() {
        return velocity;
    }
    public double pitch() {
        return pitch;
    }

    public void update(double xR, double yR, double zR, double xG, double yG, double zG, double vxR, double vyR, double vzR) {
        this.xR = xR;
        this.yR = yR;
        this.zR = zR;
        this.xG = xG;
        this.yG = yG;
        this.zG = zG;
        this.vxR = vxR;
        this.vyR = vyR;
        this.vzR = vzR;
        double staticFieldPitch = staticFieldPitch();
        double dynamicRobotPitch = dynamicShooterPitch(staticFieldPitch);
        if (dynamicRobotPitch > ShooterConstants.HOOD_UPPER_ANGLE) {
            staticFieldPitch = robotToFieldPitch(ShooterConstants.HOOD_UPPER_ANGLE);
        } else if (dynamicRobotPitch < ShooterConstants.HOOD_LOWER_ANGLE) {
            staticFieldPitch = robotToFieldPitch(ShooterConstants.HOOD_LOWER_ANGLE);
        }
        double newPitch = dynamicShooterPitch(staticFieldPitch);
        double newYaw = dynamicShooterYaw(staticFieldPitch);
        double newVelocity = dynamicShooterV(staticFieldPitch);
        if (Double.isFinite(newPitch) && Double.isFinite(newYaw) && Double.isFinite(newVelocity) && d() > 1e-6) {
            pitch = newPitch;
            yaw = newYaw;
            velocity = newVelocity;
        }
    }
}
