package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.collect.Alliance;
import org.firstinspires.ftc.teamcode.collect.CollectResult;
import org.firstinspires.ftc.teamcode.collect.FieldFrame;
import org.firstinspires.ftc.teamcode.collect.PathFollower;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class AutoTest {
    /** Drives each path in `steps` loop updates, then sits at its end pose. */
    static final class FakeDrive implements PathFollower {
        Pose pose;
        Path path;
        int left;
        int steps = 3;
        final List<Pose> ends = new ArrayList<Pose>();

        FakeDrive(Pose p) { pose = p; }

        void tick() {
            if (path != null && left > 0 && --left == 0) {
                pose = path.endPose();
                ends.add(pose);
            }
        }

        @Override public void follow(Path p) { path = p; left = steps; }
        @Override public boolean isBusy() { return left > 0; }
        @Override public Pose pose() { return pose; }
        @Override public Pose closestPose() { return null; }
        @Override public void stop() { left = 0; }
        @Override public void hold(Pose p) { }
    }

    static final class FakeShooter implements AutoParts.Shooter {
        boolean readyNow = true;
        ShotSolver.Shot last;
        int aims;
        @Override public void aim(ShotSolver.Shot s) { last = s; aims++; }
        @Override public boolean ready() { return readyNow; }
        @Override public void idle() { }
        @Override public boolean atBallYaw() { return true; }
    }

    static final class FakeIntake implements AutoParts.Intake {
        String state = "OFF";
        int count;
        int shoots;
        @Override public void intake() { state = "INTAKE"; }
        @Override public void stop() { state = "OFF"; }
        @Override public void shoot() { state = "SHOOT"; count = 0; shoots++; }
        @Override public int ballCount() { return count; }
        @Override public int capacity() { return 4; }
    }

    static final class FakeCollector implements AutoParts.Collector {
        final FakeIntake in;
        final int balls;
        boolean done, stopped;
        FakeCollector(FakeIntake in, int balls) { this.in = in; this.balls = balls; }
        @Override public void start(long now) { }
        @Override public void update(long now) { in.count = balls; done = true; }
        @Override public boolean isDone() { return done; }
        @Override public void stop() { stopped = true; }
        @Override public CollectResult result() { return balls > 0 ? CollectResult.FULL : CollectResult.NO_TARGETS; }
    }

    private FakeDrive drive;
    private FakeShooter shooter;
    private FakeIntake intake;
    private int collects;
    private int ballsPerCollect = 4;
    private FakeCollector lastCollector;
    private long now;

    @Before
    public void setUp() {
        drive = new FakeDrive(AutoRoute.start(Alliance.RED));
        shooter = new FakeShooter();
        intake = new FakeIntake();
        collects = 0;
        now = 1000;
        AutoConfig.AUTO_LENGTH_SEC = 30;
        AutoConfig.PARK_RESERVE_SEC = 3.5;
        AutoConfig.TIP_COLLECT_SEC = 5;
        AutoConfig.TIP_EMPTY_ROUNDS = 2;
        AutoConfig.SPINUP_TIMEOUT_MS = 1500;
        AutoConfig.FEED_MS = 1200;
    }

    private AutoSequencer sequencer(Alliance a) {
        Pose goal = ShotSolver.goal(a, new TeamFieldFrame(new FieldFrame(180)));
        return new AutoSequencer(a, goal, drive, shooter, intake, () -> {
            collects++;
            lastCollector = new FakeCollector(intake, ballsPerCollect);
            return lastCollector;
        });
    }

    /** Runs loops of `dtMs` until done or `maxMs` of match time. */
    private void run(AutoSequencer s, long dtMs, long maxMs) {
        long end = now + maxMs;
        while (s.phase() != AutoSequencer.Phase.DONE && now < end) {
            now += dtMs;
            drive.tick();
            s.update(now);
        }
    }

    // ---- route ----

    @Test
    public void redRouteMatchesThePathFileAndStaysOnOurHalf() {
        List<AutoLeg> legs = AutoRoute.legs(Alliance.RED);
        assertEquals(8, legs.size());
        assertEquals(126.73, legs.get(1).endX, 1e-9);
        assertEquals(93.5, legs.get(3).endX, 1e-9);
        assertEquals(133.2, legs.get(6).endX, 1e-9);
        for (AutoLeg l : legs) {
            assertTrue(l.name + " on the red half", l.endX > 72);
            for (double[] c : l.controls) {
                assertTrue(l.name + " control on the red half", c[0] > 72);
            }
        }
        assertTrue(AutoRoute.park(Alliance.RED).endX > 72);
    }

    @Test
    public void blueRouteIsTheRedRouteTurnedHalfAboutTheCentre() {
        List<AutoLeg> red = AutoRoute.legs(Alliance.RED);
        List<AutoLeg> blue = AutoRoute.legs(Alliance.BLUE);
        for (int i = 0; i < red.size(); i++) {
            assertEquals(144 - red.get(i).endX, blue.get(i).endX, 1e-9);
            assertEquals(144 - red.get(i).endY, blue.get(i).endY, 1e-9);
            assertTrue(blue.get(i).endX < 72);
            assertEquals(red.get(i).action, blue.get(i).action);
        }
        Pose rs = AutoRoute.start(Alliance.RED), bs = AutoRoute.start(Alliance.BLUE);
        assertEquals(144 - rs.x(), bs.x(), 1e-9);
        assertEquals(Math.toRadians(270), bs.heading(), 1e-9);
    }

    @Test
    public void legHeadingsFollowThePathFile() {
        List<AutoLeg> legs = AutoRoute.legs(Alliance.RED);
        Pose afterFlower = legs.get(1).endPose(new Pose(84.04, 132.93, Math.toRadians(270)));
        assertEquals(0, afterFlower.heading(), Math.toRadians(5));             // facing the red-wall flower
        Pose bottom = legs.get(3).endPose(new Pose(119.21, 94.05, 0));
        assertEquals(-Math.PI / 2, Angles(bottom.heading()), Math.toRadians(10)); // facing the bottom flower
        Pose garden = legs.get(6).endPose(new Pose(82.5, 115.9, Math.PI / 2));
        assertEquals(Math.PI / 2, garden.heading(), 1e-6);
    }

    private static double Angles(double h) {
        return org.firstinspires.ftc.teamcode.perception.Angles.wrap(h);
    }

    // ---- shot ----

    @Test
    public void goalIsOurUpCellAndYawIsRobotRelative() {
        TeamFieldFrame f = new TeamFieldFrame(new FieldFrame(180));
        Pose red = ShotSolver.goal(Alliance.RED, f);
        Pose blue = ShotSolver.goal(Alliance.BLUE, f);
        assertEquals(72, red.x(), 1e-6);
        assertEquals(72 + 239 / 25.4, red.y(), 1e-6);       // audience side
        assertEquals(72 - 239 / 25.4, blue.y(), 1e-6);
        // Robot east of the goal facing north: the goal is to its left (CCW +90).
        ShotSolver.Shot s = ShotSolver.solve(new Pose(red.x() + 48, red.y(), Math.PI / 2), red);
        assertEquals(Math.PI / 2, s.turretYawRad, 1e-9);
        assertEquals(48, s.distanceIn, 1e-9);
    }

    @Test
    public void shotTableInterpolatesAndClamps() {
        List<double[]> t = ShotSolver.parseTable("48,1100,16; 24,900,12 ;bad;96,1500,24");
        assertEquals(3, t.size());
        assertEquals(24, t.get(0)[0], 1e-9);                 // sorted
        assertEquals(1000, ShotSolver.lookup(t, 36)[0], 1e-9);
        assertEquals(14, ShotSolver.lookup(t, 36)[1], 1e-9);
        assertEquals(900, ShotSolver.lookup(t, 5)[0], 1e-9);
        assertEquals(24, ShotSolver.lookup(t, 200)[1], 1e-9);
    }

    // ---- sequence ----

    @Test
    public void routeRunsInOrderShootsFiveTimesAndParks() {
        AutoConfig.AUTO_LENGTH_SEC = 60;       // plenty: no time pressure
        AutoConfig.TIP_EMPTY_ROUNDS = 1;
        ballsPerCollect = 0;                   // tip game finds nothing -> parks
        AutoSequencer s = sequencer(Alliance.RED);
        s.start(now);
        run(s, 50, 60_000);
        assertEquals(AutoSequencer.Phase.DONE, s.phase());
        assertEquals(5, intake.shoots);        // preload, bottom flower, backed off, after drive up, garden
        assertEquals(1, collects);
        List<Pose> ends = drive.ends;
        // 7 route legs + park: the 0.7 in preload leg is skipped (shot from the start spot), and no
        // ball means no tip shot.
        assertEquals(8, ends.size());
        Pose park = ends.get(ends.size() - 1);
        assertEquals(124.9, park.x(), 1e-6);
        assertEquals(48.9, park.y(), 1e-6);
    }

    @Test
    public void tipGameCollectsAndShootsUntilTimeThenParks() {
        AutoConfig.AUTO_LENGTH_SEC = 120;
        AutoSequencer s = sequencer(Alliance.RED);
        s.start(now);
        run(s, 50, 120_000);
        assertEquals(AutoSequencer.Phase.DONE, s.phase());
        assertTrue("several tip rounds", collects >= 3);
        assertEquals(5 + collects - (lastCollector.stopped ? 1 : 0), intake.shoots, 1);
        assertTrue("parked before the end", s.remainingSec(now) >= 0);
    }

    @Test
    public void timeGuardDropsTheRouteAndParks() {
        AutoConfig.AUTO_LENGTH_SEC = 8;        // far too short for the route
        AutoSequencer s = sequencer(Alliance.RED);
        s.start(now);
        run(s, 50, 20_000);
        assertEquals(AutoSequencer.Phase.DONE, s.phase());
        assertEquals("park", s.leg().name);
        assertEquals("OFF", intake.state);
        assertTrue(s.remainingSec(now) > 0);
        assertTrue(s.log().toString().contains("time: park"));
    }

    @Test
    public void spinUpWaitsForReadyThenFiresOnTimeout() {
        shooter.readyNow = false;
        AutoSequencer s = sequencer(Alliance.RED);
        s.start(now);
        while (s.phase() != AutoSequencer.Phase.SPINUP) { now += 50; drive.tick(); s.update(now); }
        long t0 = now;
        while (s.phase() == AutoSequencer.Phase.SPINUP) { now += 50; drive.tick(); s.update(now); }
        assertTrue(now - t0 >= AutoConfig.SPINUP_TIMEOUT_MS);
        assertEquals(1, intake.shoots);
        assertTrue(shooter.aims > 0);
        assertTrue(s.log().toString().contains("spin-up timeout"));
    }

    @Test
    public void flowerIntakeEndsEarlyWhenFull() {
        AutoSequencer s = sequencer(Alliance.RED);
        s.start(now);
        while (!(s.phase() == AutoSequencer.Phase.HOLD_INTAKE)) { now += 50; drive.tick(); s.update(now); }
        assertEquals("first flower", s.leg().name);
        assertEquals("INTAKE", intake.state);
        intake.count = 4;
        now += 50; drive.tick(); s.update(now);
        assertEquals("back off flower", s.leg().name);
        assertFalse(s.phase() == AutoSequencer.Phase.HOLD_INTAKE);
    }
}
