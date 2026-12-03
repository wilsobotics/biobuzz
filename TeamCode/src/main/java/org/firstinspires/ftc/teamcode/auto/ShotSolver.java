package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.FieldMap;
import org.firstinspires.ftc.teamcode.collect.Alliance;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;
import org.firstinspires.ftc.teamcode.perception.Angles;

import java.util.ArrayList;
import java.util.List;

/**
 * Standing-still shot (no shoot-on-the-move): turret yaw at the alliance's up CELL, and flywheel
 * speed + hood angle from {@link AutoConfig#SHOT_TABLE} by distance. Turret offset from the robot
 * centre is not modelled yet (needs the CAD number).
 */
public final class ShotSolver {
    private ShotSolver() {
    }

    public static final class Shot {
        /** Turret yaw relative to the robot's front, CCW+ (rad), in (-pi, pi]. */
        public final double turretYawRad;
        public final double distanceIn;
        public final double flywheelTicksPerSec;
        public final double hoodDeg;

        Shot(double turretYawRad, double distanceIn, double flywheel, double hoodDeg) {
            this.turretYawRad = turretYawRad;
            this.distanceIn = distanceIn;
            this.flywheelTicksPerSec = flywheel;
            this.hoodDeg = hoodDeg;
        }
    }

    /**
     * The alliance's start-up CELL centre on the floor, Pedro frame. Red is up on the audience side
     * of the pivot, blue on the far side (FieldMap, setup guide 11.1).
     */
    public static Pose goal(Alliance a, TeamFieldFrame frame) {
        double side = a == Alliance.RED ? FieldMap.HIVE_RED_UP_CELL_SIDE : FieldMap.HIVE_BLUE_UP_CELL_SIDE;
        return frame.toPedro(0, side * FieldMap.HIVE_CELL_SEPARATION_MM / 2.0, 0);
    }

    public static Shot solve(Pose robot, Pose goal) {
        double dx = goal.x() - robot.x();
        double dy = goal.y() - robot.y();
        double dist = Math.hypot(dx, dy);
        double yaw = Angles.wrap(Math.atan2(dy, dx) - robot.heading());
        double[] row = lookup(table(), dist);
        return new Shot(yaw, dist, row[0], row[1]);
    }

    private static String tableSource;
    private static List<double[]> tableCache = new ArrayList<double[]>();

    /**
     * The parsed shot table, re-parsed only when the dashboard edits SHOT_TABLE. solve() runs every
     * loop while the driver holds R2, so splitting and sorting the string there is 50 allocations a
     * second for a value that changes about once a session.
     */
    private static List<double[]> table() {
        String source = AutoConfig.SHOT_TABLE;
        if (!source.equals(tableSource)) {
            tableSource = source;
            tableCache = parseTable(source);
        }
        return tableCache;
    }

    /** {flywheel, hood} at this distance: linear between rows, clamped at the ends. */
    static double[] lookup(List<double[]> table, double dist) {
        if (table.isEmpty()) {
            return new double[]{0, 0};
        }
        double[] first = table.get(0);
        if (dist <= first[0]) {
            return new double[]{first[1], first[2]};
        }
        for (int i = 1; i < table.size(); i++) {
            double[] a = table.get(i - 1);
            double[] b = table.get(i);
            if (dist <= b[0]) {
                double t = (dist - a[0]) / (b[0] - a[0]);
                return new double[]{a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])};
            }
        }
        double[] last = table.get(table.size() - 1);
        return new double[]{last[1], last[2]};
    }

    /** "dist,velocity,hood;..." sorted by distance; malformed rows are skipped. */
    static List<double[]> parseTable(String s) {
        ArrayList<double[]> out = new ArrayList<double[]>();
        if (s == null) {
            return out;
        }
        for (String part : s.split(";")) {
            String[] f = part.trim().split(",");
            if (f.length != 3) {
                continue;
            }
            try {
                out.add(new double[]{Double.parseDouble(f[0].trim()), Double.parseDouble(f[1].trim()),
                        Double.parseDouble(f[2].trim())});
            } catch (NumberFormatException e) {
                // skip it
            }
        }
        java.util.Collections.sort(out, (x, y) -> Double.compare(x[0], y[0]));
        return out;
    }
}
