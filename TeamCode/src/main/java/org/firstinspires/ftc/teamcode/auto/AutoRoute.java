package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoLeg.pts;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.AutoLeg.Action;
import org.firstinspires.ftc.teamcode.auto.AutoLeg.Heading;
import org.firstinspires.ftc.teamcode.collect.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The hardcoded auto phases, copied from the drivetrain team's Pedro Visualizer file
 * ("path.pp", 2 Dec 2026, red). Blue is the same route turned half a turn about the field centre,
 * as the field is (FieldMap mirrors every zone that way).
 *
 * Preload shot -> right FLOWER intake -> bottom FLOWER: shoot, intake -> back off, shoot ->
 * drive up intaking -> shoot -> GARDEN intake -> shoot -> [tip game] -> park.
 */
public final class AutoRoute {
    private AutoRoute() {
    }

    public static final double START_X = 83.37, START_Y = 132.86, START_HEADING_DEG = 90;

    private static final List<AutoLeg> RED;
    private static final AutoLeg RED_PARK = new AutoLeg("park", 124.9, 48.9, pts(122.3, 99.7),
            Heading.REVERSE_TANGENT, 0, false, Action.NONE);

    static {
        ArrayList<AutoLeg> l = new ArrayList<AutoLeg>();
        l.add(new AutoLeg("shoot preload", 84.04, 132.93, pts(),
                Heading.LINEAR, 270, false, Action.SHOOT));
        l.add(new AutoLeg("first flower", 126.73, 93.81, pts(94.94, 93.31),
                Heading.TANGENT, 0, true, Action.INTAKE_FLOWER));
        l.add(new AutoLeg("back off flower", 119.21, 94.05, pts(),
                Heading.CONSTANT, 0, true, Action.NONE));
        l.add(new AutoLeg("bottom flower", 93.5, 13.5, pts(121.3, 57.7, 109.2, 49.5, 91.9, 38.3),
                Heading.TANGENT, 0, false, Action.SHOOT_THEN_INTAKE_FLOWER));
        l.add(new AutoLeg("back off bottom flower", 94.2, 25.4, pts(),
                Heading.CONSTANT, 270, true, Action.SHOOT));
        l.add(new AutoLeg("drive up intaking", 82.5, 115.9, pts(78.4, 36.3),
                Heading.TANGENT, 0, true, Action.SHOOT));
        l.add(new AutoLeg("garden", 133.2, 133.1, pts(131.3, 106.3),
                Heading.CONSTANT, 90, true, Action.INTAKE_GARDEN));
        l.add(new AutoLeg("garden shot", 82.2, 120.7, pts(),
                Heading.CONSTANT, 90, false, Action.SHOOT));
        RED = Collections.unmodifiableList(l);
    }

    public static List<AutoLeg> legs(Alliance a) {
        if (a == Alliance.RED) {
            return RED;
        }
        ArrayList<AutoLeg> out = new ArrayList<AutoLeg>();
        for (AutoLeg leg : RED) {
            out.add(leg.rotated());
        }
        return out;
    }

    public static AutoLeg park(Alliance a) {
        return a == Alliance.RED ? RED_PARK : RED_PARK.rotated();
    }

    /** The tip-game shot leg, a straight line from wherever collect ended. */
    public static AutoLeg tipShot(Alliance a) {
        AutoLeg red = new AutoLeg("tip shot", AutoConfig.TIP_SHOT_X, AutoConfig.TIP_SHOT_Y, pts(),
                Heading.LINEAR, AutoConfig.TIP_SHOT_HEADING_DEG, false, Action.SHOOT);
        return a == Alliance.RED ? red : red.rotated();
    }

    public static Pose start(Alliance a) {
        Pose red = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        return a == Alliance.RED ? red
                : new Pose(144 - red.x(), 144 - red.y(), red.heading() + Math.PI);
    }
}
