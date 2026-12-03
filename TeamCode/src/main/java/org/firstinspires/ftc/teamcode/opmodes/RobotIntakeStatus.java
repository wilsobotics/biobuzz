package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.IntakeConfig;
import org.firstinspires.ftc.teamcode.collect.IntakeStatus;

import java.util.function.IntSupplier;

/**
 * The real intake as the collect command sees it: the beam-break ball count and the capacity
 * from {@link Intake}. Read live, so a count the intake changes (a new ball, or the reset to 0
 * when it shoots) shows up on the next loop. The OpMode must still call {@code intake.periodic()}.
 */
public final class RobotIntakeStatus implements IntakeStatus {
    private final IntSupplier count;
    private final IntSupplier capacity;

    public RobotIntakeStatus(Intake intake) {
        this(intake::getBallCount, () -> IntakeConfig.maxBalls);
    }

    /** For tests and for intakes other than {@link Intake}. */
    public RobotIntakeStatus(IntSupplier count, IntSupplier capacity) {
        this.count = count;
        this.capacity = capacity;
    }

    @Override public int ballCount() { return Math.max(0, count.getAsInt()); }

    /** At least 1: a capacity of 0 would make the robot count as full before it starts. */
    @Override public int capacity() { return Math.max(1, capacity.getAsInt()); }
}
