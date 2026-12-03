package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

public class RobotIntakeStatusTest {
    @Test
    public void countIsReadLiveIncludingTheResetWhenShooting() {
        AtomicInteger count = new AtomicInteger(0);
        RobotIntakeStatus status = new RobotIntakeStatus(count::get, () -> 4);

        count.set(3);
        assertEquals(3, status.ballCount());
        assertFalse(status.isFull());

        count.set(4);
        assertTrue(status.isFull());

        count.set(0);   // Intake.shoot() zeroes its count
        assertEquals(0, status.ballCount());
        assertFalse(status.isFull());
    }

    @Test
    public void capacityChangesAreSeen() {
        AtomicInteger capacity = new AtomicInteger(4);
        RobotIntakeStatus status = new RobotIntakeStatus(() -> 3, capacity::get);
        assertFalse(status.isFull());
        capacity.set(3);   // e.g. the AutoTuner or a stored setting lowered maxBalls
        assertTrue(status.isFull());
    }

    @Test
    public void badValuesAreClamped() {
        RobotIntakeStatus status = new RobotIntakeStatus(() -> -2, () -> 0);
        assertEquals(0, status.ballCount());
        assertEquals(1, status.capacity());
        assertFalse(status.isFull());
    }
}
