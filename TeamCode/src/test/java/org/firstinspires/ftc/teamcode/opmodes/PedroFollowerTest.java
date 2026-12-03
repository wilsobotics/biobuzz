package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;

import org.junit.Test;

import java.util.Collections;
import java.util.Map;

/**
 * The auto cannot run without a Follower, and the Follower cannot be built without a complete
 * {@link com.pedropathing.algorithm.ForesightConfig}. That configuration is all required fields with
 * no defaults, so a missing one only shows up at run time - on the field. This test builds a
 * follower with {@code Constants.algorithm()}, as {@code RobotHooks.createFollower} does, with the
 * hardware replaced by fakes, and checks that it accepts a path and commands power.
 */
public class PedroFollowerTest {

    @Test
    public void followerBuildsAndFollowsAPath() {
        FakeLocalizer localizer = new FakeLocalizer();
        FakeDrivetrain drivetrain = new FakeDrivetrain();
        Follower follower = new Follower(localizer, drivetrain,
                Constants.algorithm());

        follower.setPose(new Pose(0, 0, 0));
        Path path = new AtomicPath(new com.pedropathing.paths.curves.Line(
                new Pose(0, 0, 0), new Pose(24, 0, 0))).constant(0);
        follower.follow(path);

        for (int i = 0; i < 5; i++) {
            follower.update();
        }

        assertEquals(0.0, follower.pose().x(), 1e-9);
        assertTrue("the follower should be busy on a fresh path", follower.following());
        assertTrue("the follower should have commanded the drivetrain", drivetrain.calls > 0);
    }

    private static final class FakeLocalizer implements Localizer {
        private Pose pose = new Pose(0, 0, 0);

        @Override public void setPose(Pose p) { pose = p; }
        @Override public void update() { /* fixed pose */ }
        @Override public MotionState state() {
            return MotionState.ofVelocity(pose, com.pedropathing.math.Velocity.zero());
        }
        @Override public void reset() { pose = new Pose(0, 0, 0); }
        @Override public Pose pose() { return pose; }
    }

    private static final class FakeDrivetrain implements Drivetrain {
        int calls;

        @Override public void drive(DrivePowers powers, boolean brake) { calls++; }
        @Override public double maxScaling(DrivePowers a, DrivePowers b) { return 1.0; }
        @Override public void stop() { }
        @Override public void stop(boolean brake) { }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
        @Override public double interpolateVelocity(double from, double to, double t) {
            return from + (to - from) * t;
        }
    }
}
