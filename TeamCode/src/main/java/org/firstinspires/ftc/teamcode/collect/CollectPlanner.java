package org.firstinspires.ftc.teamcode.collect;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.skeletonarmy.marrow.weaver.HeadingPolicy;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.weaver.WeaverBuilder;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.perception.MapBall;
import org.firstinspires.ftc.teamcode.perception.PerceptionConfig;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Set;

/** Chooses targets from the ball map and turns them into a Weaver route and a Pedro path. */
public final class CollectPlanner {
    public static final class Plan {
        public final Path path;
        public final List<MapBall> targets;
        public final List<Point> preview;

        Plan(Path path, List<MapBall> targets, List<Point> preview) {
            this.path = path;
            this.targets = targets;
            this.preview = preview;
        }
    }

    private final FieldFrame frame;
    private String lastError = "";

    public CollectPlanner(FieldFrame frame) {
        this.frame = frame;
    }

    /** Pushes our robot/intake geometry into Weaver's global config. */
    public static void applyWeaverConfig() {
        Weaver.setConfig(new PathConfig()
                .intakeWidth(CollectConfig.INTAKE_WIDTH_IN)
                .robotWidth(CollectConfig.ROBOT_LENGTH_IN)    // Weaver: along the forward axis
                .robotHeight(CollectConfig.ROBOT_WIDTH_IN)    // Weaver: across the forward axis
                .clearance(CollectConfig.CLEARANCE_IN));
    }

    public List<MapBall> chooseTargets(Pose robot, List<MapBall> candidates, final CollectRequest req,
                                       AllowedArea area, int capacityLeft, Set<Integer> skip) {
        int budget = capacityLeft;
        if (req.maxTargets > 0) {
            budget = Math.min(budget, req.maxTargets);
        }
        ArrayList<MapBall> pool = new ArrayList<MapBall>();
        for (MapBall b : candidates) {
            if (b.isTarget() && req.classes.contains(b.ballClass()) && !skip.contains(b.id()) && area.targetOk(b)) {
                pool.add(b);
            }
        }
        final double rx = robot.x();
        final double ry = robot.y();
        Collections.sort(pool, new Comparator<MapBall>() {
            @Override
            public int compare(MapBall a, MapBall b) {
                return Double.compare(score(a), score(b));
            }

            private double score(MapBall m) {
                return m.distanceTo(rx, ry) / req.weight(m.ballClass());
            }
        });
        ArrayList<MapBall> out = new ArrayList<MapBall>();
        int used = 0;
        MapBall maybeTwoFallback = null;   // first maybe-two that only missed for being counted as two
        for (MapBall b : pool) {
            if (used >= budget || out.size() >= CollectConfig.MAX_WEAVER_TARGETS) {
                break;
            }
            int cost = b.maybeTwo() ? 2 : 1;
            if (used + cost <= budget) {
                out.add(b);
                used += cost;
            } else if (maybeTwoFallback == null && b.maybeTwo() && budget - used >= 1) {
                maybeTwoFallback = b;
            }
        }
        // A "maybe two" may be one ball: better than an empty list.
        if (out.isEmpty() && maybeTwoFallback != null) {
            out.add(maybeTwoFallback);
        }
        return out;
    }

    /**
     * Field obstacles + the AUTO opponent-half barrier (whenever we are on our half; off it, none, so
     * we can drive home) + the preset's bands (only when we are inside the preset) + any providers.
     */
    public List<Zone> obstacles(Pose robot, AllowedArea area, List<ObstacleProvider> providers) {
        ArrayList<Zone> z = new ArrayList<Zone>(FieldGeometry.staticObstacles(frame));
        if (area.onOwnHalfPedro(robot.x(), robot.y())) {
            z.addAll(area.autoBarrierZones());
        }
        if (area.containsPedro(robot.x(), robot.y())) {
            z.addAll(area.presetBandZones());
        }
        for (ObstacleProvider p : providers) {
            z.addAll(p.obstacles());
        }
        return z;
    }

    public Plan plan(Pose robot, List<MapBall> targets, List<Zone> obstacles) {
        if (targets.isEmpty()) {
            lastError = "no targets";
            return null;
        }
        // Weaver puts the intake at the robot centre; ours is INTAKE_REACH_IN in front. A ball near an
        // obstacle is aimed at the pose where our intake reaches it instead (see touchPoint()).
        ArrayList<Point> aims = new ArrayList<Point>();
        WeaverBuilder builder = Weaver.builder()
                .start(PedroPathingConverter.toPoint(robot))
                .obstacles(obstacles);
        for (MapBall b : targets) {
            Point touch = touchPoint(b.x(), b.y(), obstacles);
            if (touch != null) {
                builder.addTarget(touch, HeadingPolicy.LOCKED);
                aims.add(touch);
            } else {
                Point plain = new Point(b.x(), b.y());
                builder.addTarget(plain);
                aims.add(plain);
            }
        }
        try {
            PathResult r = builder.build();
            ArrayList<MapBall> visited = new ArrayList<MapBall>();
            boolean[] used = new boolean[targets.size()];
            for (Point p : r.getVisitedTargets()) {
                int best = -1;
                double bestD = 0.5;
                for (int i = 0; i < aims.size(); i++) {
                    double d = used[i] ? Double.POSITIVE_INFINITY : aims.get(i).distanceTo(p);
                    if (d <= bestD) {
                        best = i;
                        bestD = d;
                    }
                }
                if (best >= 0) {
                    visited.add(targets.get(best));
                    used[best] = true;
                }
            }
            if (visited.isEmpty()) {
                lastError = "Weaver reached no targets";
                return null;
            }
            return new Plan(PedroPathingConverter.toPath(r), visited, r.getPath().sample(8));
        } catch (RuntimeException e) {
            lastError = e.toString();
            return null;
        }
    }

    /**
     * For a ball within TOUCH_TRIGGER_IN of an obstacle: the robot pose (centre and heading) at which
     * our front intake, INTAKE_REACH_IN ahead of the centre, has pushed TOUCH_PUSH_IN past the ball,
     * approaching straight away from the nearest obstacle. Null for a ball in open floor (Weaver's
     * centre-over-the-ball path picks it up on the way), inside an obstacle, or with no clear normal.
     */
    static Point touchPoint(double bx, double by, List<Zone> obstacles) {
        Zone nearest = null;
        double dMin = Double.POSITIVE_INFINITY;
        Point ball = new Point(bx, by);
        for (Zone z : obstacles) {
            double d = z.distanceTo(ball);
            if (d < dMin) {
                dMin = d;
                nearest = z;
            }
        }
        if (nearest == null || dMin >= CollectConfig.TOUCH_TRIGGER_IN || dMin <= 1e-6) {
            return null;
        }
        double e = 0.25;
        double nx = nearest.distanceTo(new Point(bx + e, by)) - nearest.distanceTo(new Point(bx - e, by));
        double ny = nearest.distanceTo(new Point(bx, by + e)) - nearest.distanceTo(new Point(bx, by - e));
        double n = Math.hypot(nx, ny);
        if (n < 1e-9 || Double.isNaN(n)) {
            return null;
        }
        nx /= n;
        ny /= n;
        double back = Math.max(0, PerceptionConfig.INTAKE_REACH_IN - CollectConfig.TOUCH_PUSH_IN);
        return new Point(bx + back * nx, by + back * ny, Math.atan2(-ny, -nx));
    }

    /**
     * A path to a look pose, arriving with its heading. The converter makes every segment
     * tangent-heading, and Weaver's LOCKED end gets there with a sharp hook in the last segment;
     * a linear heading over the whole path turns the robot steadily from its current heading to
     * the look heading instead (fine for a holonomic drive).
     */
    public Plan planTo(Pose robot, Pose dest, List<Zone> obstacles) {
        try {
            PathResult r = Weaver.builder()
                    .start(PedroPathingConverter.toPoint(robot))
                    .end(new Point(dest.x(), dest.y(), dest.heading()), HeadingPolicy.LOCKED)
                    .obstacles(obstacles)
                    .build();
            Path path = PedroPathingConverter.toPath(r).linear(robot.heading(), dest.heading());
            return new Plan(path, Collections.<MapBall>emptyList(), r.getPath().sample(8));
        } catch (RuntimeException e) {
            lastError = e.toString();
            return null;
        }
    }

    public String lastError() {
        return lastError;
    }
}
