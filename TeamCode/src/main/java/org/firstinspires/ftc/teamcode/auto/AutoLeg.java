package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * One drive of the hardcoded auto, in the Pedro frame (inches), plus what to do on arrival.
 * The curve starts wherever the robot is when the leg begins.
 */
public final class AutoLeg {
    public enum Heading { TANGENT, REVERSE_TANGENT, CONSTANT, LINEAR }

    /** What happens once the robot arrives. */
    public enum Action { NONE, SHOOT, INTAKE_FLOWER, INTAKE_GARDEN, SHOOT_THEN_INTAKE_FLOWER }

    public final String name;
    public final double endX, endY;
    public final List<double[]> controls;   // {x, y}, in order
    public final Heading heading;
    /** CONSTANT: the heading; LINEAR: the end heading (deg). Unused for the tangents. */
    public final double headingDeg;
    /** Rollers on while driving. */
    public final boolean intakeWhileDriving;
    public final Action action;

    public AutoLeg(String name, double endX, double endY, List<double[]> controls, Heading heading,
                   double headingDeg, boolean intakeWhileDriving, Action action) {
        this.name = name;
        this.endX = endX;
        this.endY = endY;
        this.controls = Collections.unmodifiableList(new ArrayList<double[]>(controls));
        this.heading = heading;
        this.headingDeg = headingDeg;
        this.intakeWhileDriving = intakeWhileDriving;
        this.action = action;
    }

    static List<double[]> pts(double... xy) {
        ArrayList<double[]> out = new ArrayList<double[]>();
        for (int i = 0; i + 1 < xy.length; i += 2) {
            out.add(new double[]{xy[i], xy[i + 1]});
        }
        return out;
    }

    /** The same leg on the other alliance: a half turn about the field centre (72, 72). */
    public AutoLeg rotated() {
        ArrayList<double[]> cs = new ArrayList<double[]>();
        for (double[] c : controls) {
            cs.add(new double[]{144 - c[0], 144 - c[1]});
        }
        return new AutoLeg(name, 144 - endX, 144 - endY, cs, heading, wrapDeg(headingDeg + 180),
                intakeWhileDriving, action);
    }

    /** The end pose; tangent legs report the curve's final tangent. */
    public Pose endPose(Pose from) {
        return path(from).endPose();
    }

    public Path path(Pose from) {
        Pose[] ps = new Pose[controls.size() + 2];
        ps[0] = new Pose(from.x(), from.y());
        for (int i = 0; i < controls.size(); i++) {
            ps[i + 1] = new Pose(controls.get(i)[0], controls.get(i)[1]);
        }
        ps[ps.length - 1] = new Pose(endX, endY);
        Path p = new AtomicPath(ps.length == 2 ? new Line(ps[0], ps[1]) : new BezierCurve(ps));
        switch (heading) {
            case TANGENT:
                return p.tangent();
            case REVERSE_TANGENT:
                return p.reverseTangent();
            case CONSTANT:
                return p.constant(Math.toRadians(headingDeg));
            default:
                return p.linear(from.heading(), Math.toRadians(headingDeg));
        }
    }

    static double wrapDeg(double d) {
        double r = d % 360;
        return r < 0 ? r + 360 : r;
    }

    @Override
    public String toString() {
        return name + " -> (" + endX + ", " + endY + ") " + heading + " " + action + " via "
                + Arrays.deepToString(controls.toArray());
    }
}
