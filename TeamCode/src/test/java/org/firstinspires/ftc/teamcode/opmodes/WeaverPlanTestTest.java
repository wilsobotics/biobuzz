package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import java.util.List;

public class WeaverPlanTestTest {
    @Test
    public void parsesPointsAndSkipsJunk() {
        List<double[]> pts = WeaverPlanTest.parsePoints(" 102,62 ; 106.5,80;bad;1,2,3;x,4;;92,46 ");
        assertEquals(3, pts.size());
        assertEquals(106.5, pts.get(1)[0], 1e-9);
        assertEquals(46, pts.get(2)[1], 1e-9);
        assertEquals(0, WeaverPlanTest.parsePoints(null).size());
    }
}
