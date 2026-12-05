package org.firstinspires.ftc.teamcode.collect;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.perception.Angles;

/**
 * The team's FieldMap / Localization frame (millimetres, origin at the field centre, +X toward the
 * red wall, +Y toward the audience, heading CCW from +X) to and from the Pedro frame we plan in.
 *
 * Our manual frame (inches, origin at the red/audience corner, x toward the blue wall, y away from
 * the audience) is that frame turned a half turn and shifted, so the conversion goes
 * team -> manual -> Pedro (via {@link FieldFrame}). This keeps the Pinpoint pose consistent with
 * PEDRO_ROTATION_DEG instead of baking in one rotation.
 */
public final class TeamFieldFrame {
    public static final double IN_MM = 25.4;

    private final FieldFrame frame;

    public TeamFieldFrame(FieldFrame frame) {
        this.frame = frame;
    }

    public static TeamFieldFrame fromConfig() {
        return new TeamFieldFrame(FieldFrame.fromConfig());
    }

    /** Team pose (mm, rad) -> Pedro pose (in, rad). */
    public Pose toPedro(double xMm, double yMm, double headingRad) {
        double[] p = frame.toPedro(72 - xMm / IN_MM, 72 - yMm / IN_MM);
        return new Pose(p[0], p[1], frame.headingToPedro(Angles.wrap(headingRad + Math.PI)));
    }

    /** Pedro pose -> team pose as {xMm, yMm, headingRad}. */
    public double[] toTeam(Pose pedro) {
        double[] m = frame.toManual(pedro.x(), pedro.y());
        double h = Angles.wrap(frame.headingToManual(pedro.heading()) - Math.PI);
        return new double[]{(72 - m[0]) * IN_MM, (72 - m[1]) * IN_MM, h};
    }
}
