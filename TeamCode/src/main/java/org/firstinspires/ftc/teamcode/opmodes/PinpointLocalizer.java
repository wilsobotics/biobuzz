package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Localization;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;

/**
 * Pedro's {@link Localizer} over the team's {@link Localization} (the goBILDA Pinpoint).
 *
 * This is the bridge that makes one pose source serve both control styles: the TeleOp drives
 * straight off {@code Localization}, and Pedro's follower reads the same odometry through this
 * class, so the auto and the TeleOp can never disagree about where the robot is.
 *
 * Velocities are finite differences of the pose: the Pinpoint does report its own velocities, but
 * {@code Localization} deliberately exposes only the pose, and differentiating two pose reads is
 * accurate enough at 50 Hz for the follower's braking maths.
 */
public final class PinpointLocalizer implements Localizer {
    private final Localization localization;
    private final TeamFieldFrame frame = TeamFieldFrame.fromConfig();

    private Pose pose = new Pose(0, 0, 0);
    private Velocity velocity = Velocity.zero();
    private Pose previous;
    private long previousNs = -1;

    public PinpointLocalizer(Localization localization) {
        this.localization = localization;
    }

    @Override
    public void setPose(Pose newPose) {
        pose = newPose;
        previous = null;
        previousNs = -1;
        velocity = Velocity.zero();
        localization.setPose(toPose2D(newPose));
    }

    @Override
    public void update() {
        localization.update();
        Pose p = read();
        long nowNs = System.nanoTime();

        if (previous != null && previousNs > 0) {
            double dt = (nowNs - previousNs) / 1e9;
            if (dt > 1e-4) {
                velocity = new Velocity((p.x() - previous.x()) / dt,
                        (p.y() - previous.y()) / dt,
                        angleDelta(previous.heading(), p.heading()) / dt);
            }
        }
        pose = p;
        previous = p;
        previousNs = nowNs;
    }

    @Override
    public MotionState state() {
        return MotionState.ofVelocity(pose, velocity);
    }

    @Override
    public void reset() {
        // Pedro's origin, not the team frame's: setPose does the frame conversion.
        setPose(new Pose(0, 0, 0));
        previous = null;
        previousNs = -1;
        velocity = Velocity.zero();
    }

    /** Last pose, in the Pedro frame. Does not touch the bus. */
    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Velocity velocity() {
        return velocity;
    }

    private Pose read() {
        Pose2D p = localization.getPose();
        return frame.toPedro(p.getX(DistanceUnit.MM), p.getY(DistanceUnit.MM),
                p.getHeading(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS));
    }

    private Pose2D toPose2D(Pose p) {
        double[] team = frame.toTeam(p);
        return new Pose2D(DistanceUnit.MM, team[0], team[1],
                org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS, team[2]);
    }

    private static double angleDelta(double from, double to) {
        double d = to - from;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}
