package org.firstinspires.ftc.teamcode.collect;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class TeamFieldFrameTest {
    private static final double HALF_FIELD_MM = 72 * 25.4;

    @Test
    public void fieldCentreIsTheCentreInEveryRotation() {
        for (int deg = 0; deg < 360; deg += 90) {
            Pose p = new TeamFieldFrame(new FieldFrame(deg)).toPedro(0, 0, 0);
            assertEquals(72, p.x(), 1e-9);
            assertEquals(72, p.y(), 1e-9);
        }
    }

    @Test
    public void manualFrameIsAHalfTurnOfTheTeamFrame() {
        // With no Pedro rotation, Pedro == our manual frame: the red/audience corner (+X, +Y) is (0, 0).
        TeamFieldFrame f = new TeamFieldFrame(new FieldFrame(0));
        Pose corner = f.toPedro(HALF_FIELD_MM, HALF_FIELD_MM, 0);
        assertEquals(0, corner.x(), 1e-9);
        assertEquals(0, corner.y(), 1e-9);
        assertEquals(Math.PI, Math.abs(corner.heading()), 1e-9);   // facing the red wall = manual -x
    }

    @Test
    public void pedroVisualizerFrameIsTheTeamFrameShifted() {
        // PEDRO_ROTATION_DEG 180 (the drivetrain's .pp file: red wall at x = 144, audience at y = 144).
        TeamFieldFrame f = new TeamFieldFrame(new FieldFrame(180));
        Pose start = f.toPedro(1578.8, 914.4, Math.PI);   // FieldMap.START_RED
        assertEquals(72 + 1578.8 / 25.4, start.x(), 1e-9);
        assertEquals(72 + 914.4 / 25.4, start.y(), 1e-9);
        assertEquals(Math.PI, Math.abs(start.heading()), 1e-9);
        Pose facingAudience = f.toPedro(0, 0, Math.PI / 2);
        assertEquals(Math.PI / 2, facingAudience.heading(), 1e-9);
    }

    @Test
    public void roundTripsInEveryRotation() {
        for (int deg = 0; deg < 360; deg += 90) {
            TeamFieldFrame f = new TeamFieldFrame(new FieldFrame(deg));
            double[] back = f.toTeam(f.toPedro(-812.0, 333.0, 0.7));
            assertEquals(-812.0, back[0], 1e-6);
            assertEquals(333.0, back[1], 1e-6);
            assertEquals(0.7, back[2], 1e-9);
        }
    }
}
