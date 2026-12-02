package org.firstinspires.ftc.teamcode.collect;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.perception.Angles;
import org.firstinspires.ftc.teamcode.perception.BallClass;
import org.firstinspires.ftc.teamcode.perception.BallMap;
import org.firstinspires.ftc.teamcode.perception.MapBall;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class CollectPlannerTest {
    private final FieldFrame frame = new FieldFrame(0);
    private final CollectPlanner planner = new CollectPlanner(frame);
    private final Pose robot = new Pose(20, 20, 0);
    private final Set<Integer> none = Collections.<Integer>emptySet();
    private BallMap map;

    @Before
    public void setUp() {
        CollectPlanner.applyWeaverConfig();
        map = new BallMap();
    }

    private List<MapBall> choose(CollectRequest req, int capacity, Set<Integer> skip) {
        return planner.chooseTargets(robot, map.all(), req, new AllowedArea(req, frame), capacity, skip);
    }

    @Test
    public void onlyRequestedClassesAndRealTargetsAreChosen() {
        MapSeeds.confirmed(map, BallClass.POLLEN, 40.0, 20.0, BallClass.BLUE_NECTAR, 30.0, 30.0);
        MapSeeds.hints(map, BallClass.POLLEN, 30.0, 40.0);
        List<MapBall> t = choose(CollectRequest.builder(Alliance.RED, false).build(), 4, none);
        assertEquals(1, t.size());
        assertEquals(BallClass.POLLEN, t.get(0).ballClass());
    }

    @Test
    public void autoKeepsToOurHalfAndOffTheMidline() {
        MapSeeds.confirmed(map, BallClass.POLLEN, 40.0, 20.0, BallClass.POLLEN, 100.0, 20.0,
                BallClass.POLLEN, 70.0, 20.0);
        List<MapBall> t = choose(CollectRequest.builder(Alliance.RED, true).build(), 4, none);
        assertEquals(1, t.size());
        assertEquals(40, t.get(0).x(), 0.5);
    }

    private static int cost(List<MapBall> t) {
        int c = 0;
        for (MapBall b : t) {
            c += b.maybeTwo() ? 2 : 1;
        }
        return c;
    }

    @Test
    public void totalCostNeverExceedsTheBudget() {
        MapSeeds.maybeTwo(map, BallClass.POLLEN, 30.0, 20.0);
        MapSeeds.confirmed(map, BallClass.POLLEN, 40.0, 20.0, BallClass.POLLEN, 45.0, 30.0);
        List<MapBall> three = choose(CollectRequest.builder(Alliance.RED, false).build(), 3, none);
        assertEquals(2, three.size());
        assertTrue(cost(three) <= 3);
        List<MapBall> one = choose(CollectRequest.builder(Alliance.RED, false).maxTargets(1).build(), 3, none);
        assertEquals(1, one.size());
        assertTrue(cost(one) <= 1);
    }

    @Test
    public void budgetOnePrefersAFurtherSingleOverANearMaybeTwo() {
        MapSeeds.maybeTwo(map, BallClass.POLLEN, 30.0, 20.0);
        MapSeeds.confirmed(map, BallClass.POLLEN, 50.0, 20.0);
        List<MapBall> t = choose(CollectRequest.builder(Alliance.RED, false).build(), 1, none);
        assertEquals(1, t.size());
        assertFalse(t.get(0).maybeTwo());
        assertEquals(50, t.get(0).x(), 0.5);
    }

    @Test
    public void budgetOneStillTakesALoneMaybeTwo() {
        MapSeeds.maybeTwo(map, BallClass.POLLEN, 30.0, 20.0);
        List<MapBall> t = choose(CollectRequest.builder(Alliance.RED, false).build(), 1, none);
        assertEquals(1, t.size());
        assertTrue(t.get(0).maybeTwo());
    }

    @Test
    public void aMaybeTwoThatWouldOverrunTheBudgetIsLeftOut() {
        MapSeeds.confirmed(map, BallClass.POLLEN, 30.0, 20.0, BallClass.POLLEN, 40.0, 20.0);
        MapSeeds.maybeTwo(map, BallClass.POLLEN, 50.0, 20.0);
        List<MapBall> t = choose(CollectRequest.builder(Alliance.RED, false).build(), 3, none);
        assertEquals(2, t.size());
        assertEquals(2, cost(t));
        for (MapBall b : t) {
            assertFalse(b.maybeTwo());
        }
    }

    @Test
    public void weightsBeatDistance() {
        // pollen scores 10/1 = 10; nectar 25/3 = 8.3, so nectar wins despite being further
        MapSeeds.confirmed(map, BallClass.POLLEN, 30.0, 20.0, BallClass.RED_NECTAR, 45.0, 20.0);
        CollectRequest req = CollectRequest.builder(Alliance.RED, false)
                .classes(BallClass.POLLEN, BallClass.RED_NECTAR).weight(BallClass.RED_NECTAR, 3.0).build();
        assertEquals(BallClass.RED_NECTAR, choose(req, 1, none).get(0).ballClass());
    }

    @Test
    public void skippedTargetsAreLeftOut() {
        MapSeeds.confirmed(map, BallClass.POLLEN, 40.0, 20.0);
        Set<Integer> skip = new HashSet<Integer>();
        skip.add(map.all().get(0).id());
        assertTrue(choose(CollectRequest.builder(Alliance.RED, false).build(), 4, skip).isEmpty());
    }

    @Test
    public void planVisitsTargetsAndProducesAPedroPath() {
        MapSeeds.confirmed(map, BallClass.POLLEN, 40.0, 20.0, BallClass.POLLEN, 30.0, 40.0);
        CollectRequest req = CollectRequest.builder(Alliance.RED, false).build();
        AllowedArea area = new AllowedArea(req, frame);
        List<MapBall> t = planner.chooseTargets(robot, map.all(), req, area, 4, none);
        CollectPlanner.Plan p = planner.plan(robot, t,
                planner.obstacles(robot, area, Collections.<ObstacleProvider>emptyList()));
        assertNotNull(planner.lastError(), p);
        assertNotNull(p.path);
        assertEquals(2, p.targets.size());
        assertTrue(p.preview.size() > 2);
    }

    @Test
    public void planToReachesALookPose() {
        CollectRequest req = CollectRequest.builder(Alliance.RED, false).build();
        AllowedArea area = new AllowedArea(req, frame);
        CollectPlanner.Plan p = planner.planTo(robot, new Pose(36, 108, Math.PI),
                planner.obstacles(robot, area, Collections.<ObstacleProvider>emptyList()));
        assertNotNull(planner.lastError(), p);
        assertTrue(p.targets.isEmpty());
    }

    private static boolean anyContains(List<Zone> zones, double x, double y) {
        for (Zone z : zones) {
            if (z.contains(new Point(x, y))) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void autoBarrierOnlyWhileOnOurHalf() {
        CollectRequest req = CollectRequest.builder(Alliance.RED, true).build();
        AllowedArea area = new AllowedArea(req, frame);
        List<ObstacleProvider> none = Collections.<ObstacleProvider>emptyList();
        List<Zone> inside = planner.obstacles(robot, area, none);
        assertEquals(6, inside.size());                      // 5 static + the opponent-half barrier
        assertTrue(anyContains(inside, 100, 20));
        List<Zone> across = planner.obstacles(new Pose(100, 20, 0), area, none);
        assertEquals(5, across.size());                      // no barrier: it must be able to drive home
        assertFalse(anyContains(across, 100, 20));
    }

    @Test
    public void autoBarrierStaysWhenTheRobotIsOutsideThePreset() {
        // RED AUTO NEAR_HALF: (20,108) is our half but outside the preset; the barrier must remain
        CollectRequest req = CollectRequest.builder(Alliance.RED, true).zone(ZonePreset.NEAR_HALF).build();
        AllowedArea area = new AllowedArea(req, frame);
        List<Zone> z = planner.obstacles(new Pose(20, 108, 0), area, Collections.<ObstacleProvider>emptyList());
        assertTrue(anyContains(z, 100, 108));
        assertFalse(anyContains(z, 20, 108));                // no preset bands round a robot outside the preset
    }

    @Test
    public void planToTurnsSmoothlyToTheLookHeading() {
        CollectRequest req = CollectRequest.builder(Alliance.RED, false).build();
        AllowedArea area = new AllowedArea(req, frame);
        Pose start = new Pose(20, 20, -Math.PI / 2);
        CollectPlanner.Plan p = planner.planTo(start, new Pose(36, 108, Math.PI),
                planner.obstacles(start, area, Collections.<ObstacleProvider>emptyList()));
        assertNotNull(planner.lastError(), p);
        assertEquals(0, Angles.wrap(p.path.endPose().heading() - Math.PI), 1e-6);
        assertEquals(0, Angles.wrap(p.path.heading(0) - start.heading()), 1e-6);
        double maxStep = 0;
        for (int i = 1; i <= 20; i++) {
            double step = Angles.wrap(p.path.heading(i / 20.0) - p.path.heading((i - 1) / 20.0));
            maxStep = Math.max(maxStep, Math.abs(step));
        }
        assertTrue("max heading step " + maxStep, maxStep < 0.5); // no last-moment hook swing
    }

    @Test
    public void plansTheRedTipSpillFromTheAutoStartInThePedroVisualizerFrame() {
        // .pp frame: red wall at x = 144 (PEDRO_ROTATION_DEG 180). Spill on the red side of the HIVE,
        // at least a robot half-width + clearance from FieldGeometry.HIVE (x 47-97, y 52.5-91.5 here).
        FieldFrame pp = new FieldFrame(180);
        CollectPlanner p = new CollectPlanner(pp);
        CollectRequest req = CollectRequest.builder(Alliance.RED, true).classes(BallClass.POLLEN).build();
        AllowedArea area = new AllowedArea(req, pp);
        MapSeeds.confirmed(map, BallClass.POLLEN, 112.0, 62.0, BallClass.POLLEN, 116.0, 80.0,
                BallClass.POLLEN, 108.0, 40.0, BallClass.POLLEN, 100.0, 110.0, BallClass.POLLEN, 30.0, 70.0);
        Pose start = new Pose(83.4, 132.9, Math.PI / 2);
        List<MapBall> chosen = p.chooseTargets(start, map.all(), req, area, 4, none);
        assertEquals(4, chosen.size());
        for (MapBall b : chosen) {
            assertTrue("blue-side ball chosen in AUTO: " + b.x(), b.x() > 72);
        }
        CollectPlanner.Plan plan = p.plan(start, chosen, p.obstacles(start, area,
                Collections.<ObstacleProvider>emptyList()));
        assertNotNull(p.lastError(), plan);
        assertEquals(4, plan.targets.size());
    }

    @Test
    public void ballsHuggingTheHiveAreUnreachable() {
        // Known limit (2 Dec 2026): FieldGeometry.HIVE is a solid block, so a ball closer to it than
        // the robot half-width + clearance cannot be planned. Matters for balls spilled by a TIP.
        FieldFrame pp = new FieldFrame(180);
        CollectPlanner p = new CollectPlanner(pp);
        MapSeeds.confirmed(map, BallClass.POLLEN, 102.0, 62.0);
        assertEquals(null, p.plan(new Pose(120, 60, 0), map.all(), FieldGeometry.staticObstacles(pp)));
    }
}
