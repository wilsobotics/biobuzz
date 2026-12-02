package org.firstinspires.ftc.teamcode.collect;

import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import java.util.ArrayList;
import java.util.List;

/**
 * BIOBUZZ field geometry in the manual frame (manual TU08 section 9, Fig. 9-2/9-4).
 * Positions are read off the drawings: verify on a real field.
 */
public final class FieldGeometry {
    private FieldGeometry() {
    }

    public static final double FIELD_CENTER = 72.0;
    /**
     * Hive frame footprint, 49.46 in across the pivots (x) by 38.95 in along the CELL swing (y),
     * centred. NOT an obstacle as a whole: the HIVE stands on two A-frames, the pivot is 44 in up
     * and the floor between the A-frames is open, so only the two bases are solid (hiveBases()).
     */
    public static final FieldRect HIVE = new FieldRect(47.0, 52.5, 97.0, 91.5);
    /** Flower centres on the perimeter walls. */
    public static final double[][] FLOWERS = {{48, 144}, {96, 0}, {0, 48}, {144, 96}};
    public static final double FLOWER_RADIUS_IN = 4.0;

    /**
     * The floor-level parts of the HIVE: the base of each A-frame, a bar along the CELL swing at
     * each pivot end of the footprint, CollectConfig.HIVE_BASE_WIDTH_IN wide.
     */
    public static FieldRect[] hiveBases() {
        double w = CollectConfig.HIVE_BASE_WIDTH_IN;
        return new FieldRect[]{
                new FieldRect(HIVE.minX, HIVE.minY, HIVE.minX + w, HIVE.maxY),
                new FieldRect(HIVE.maxX - w, HIVE.minY, HIVE.maxX, HIVE.maxY)};
    }

    /**
     * Whether a manual-frame point is in a structure (a hive base or a flower), grown by margin:
     * a ball there is against the frame or stored, not in open play. The floor under the HIVE,
     * between the bases, is open play (balls a TIP spills land there).
     */
    public static boolean inStructure(double x, double y, double margin) {
        for (FieldRect b : hiveBases()) {
            if (x >= b.minX - margin && x <= b.maxX + margin && y >= b.minY - margin && y <= b.maxY + margin) {
                return true;
            }
        }
        for (double[] c : FLOWERS) {
            if (Math.hypot(x - c[0], y - c[1]) <= FLOWER_RADIUS_IN + margin) {
                return true;
            }
        }
        return false;
    }

    /** AUTO sides (manual G402): columns A-C red, D-F blue. */
    public static FieldRect ownHalf(Alliance a) {
        return a == Alliance.RED ? new FieldRect(0, 0, 72, 144) : new FieldRect(72, 0, 144, 144);
    }

    public static List<Zone> staticObstacles(FieldFrame f) {
        ArrayList<Zone> out = new ArrayList<Zone>();
        for (FieldRect b : hiveBases()) {
            out.add(rectZone(b, f));
        }
        for (double[] c : FLOWERS) {
            double[] p = f.toPedro(c[0], c[1]);
            out.add(new CircleZone(new Point(p[0], p[1]), FLOWER_RADIUS_IN));
        }
        return out;
    }

    public static Zone rectZone(FieldRect r, FieldFrame f) {
        double[] a = f.toPedro(r.minX, r.minY);
        double[] b = f.toPedro(r.maxX, r.minY);
        double[] c = f.toPedro(r.maxX, r.maxY);
        double[] d = f.toPedro(r.minX, r.maxY);
        return new PolygonZone(new Point(a[0], a[1]), new Point(b[0], b[1]),
                new Point(c[0], c[1]), new Point(d[0], d[1]));
    }
}
