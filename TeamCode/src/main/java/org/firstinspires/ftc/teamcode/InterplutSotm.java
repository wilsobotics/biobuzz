package org.firstinspires.ftc.teamcode;
import com.seattlesolvers.solverslib.util.InterpLUT;

public class InterplutSotm {
    InterpLUT distanceToRpm;
    InterpLUT distanceToPitchM;
    InterpLUT distanceToPitchC;

    private static final double G = 386.08858;
    double xG = 0;
    double yG = 0;
    double zG = 0;
    double xR = 0;
    double yR = 0;
    double zR = 0;
    double vxR = 0;
    double vyR = 0;
    double vzR = 0;
    double rpm = 0;
    double pitch = 0;
    double yaw = 0;
    double velocity = 0;

    public InterplutSotm() {
        distanceToRpm = new InterpLUT();
        //distanceToRpm.add(1.1, 0.2);
        distanceToRpm.createLUT();

        distanceToPitchM = new InterpLUT();
        //distanceToRpm.add(1.1, 0.2);
        distanceToPitchM.createLUT();

        distanceToPitchC = new InterpLUT();
        //distanceToRpm.add(1.1, 0.2);
        distanceToPitchC.createLUT();
    }

    public void update(double xR, double yR, double zR, double xG, double yG, double zG, double vxR, double vyR, double vzR, double rpm) {
        this.xR = xR;
        this.yR = yR;
        this.zR = zR;
        this.xG = xG;
        this.yG = yG;
        this.zG = zG;
        this.vxR = vxR;
        this.vyR = vyR;
        this.vzR = vzR;
        this.rpm = rpm;

        double d = d();
        velocity = distanceToRpm.get(d);
        pitch = distanceToPitchM.get(d) * this.rpm + distanceToPitchC.get(d);
        yaw = staticFieldYaw();
    }

    public double d() { return Math.hypot(xG - xR, yG - yR); }

    public double staticFieldYaw() {return Math.atan2((yG - yR), (xG - xR));}

    public double pitch() {
        return pitch;
    }
    public double yaw() {
        return yaw;
    }

    public double velocity() {
        return velocity;
    }

    
}
