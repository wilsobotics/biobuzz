package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.IntakeConfig;

/** The auto's view of the intake team's {@link Intake}. The OpMode still calls intake.periodic(). */
public final class RobotIntake implements AutoParts.Intake {
    private final Intake in;

    public RobotIntake(Intake in) {
        this.in = in;
    }

    /** Rollers on; a full intake stays FULL (holding) instead of restarting. */
    @Override
    public void intake() {
        Intake.IntakeState s = in.getState();
        if (s != Intake.IntakeState.INTAKE && s != Intake.IntakeState.FULL && s != Intake.IntakeState.EJECT) {
            in.intake();
        }
    }

    /** Rollers off, but a full intake keeps holding its balls. */
    @Override
    public void stop() {
        Intake.IntakeState s = in.getState();
        if (s != Intake.IntakeState.FULL && s != Intake.IntakeState.EJECT && s != Intake.IntakeState.OFF) {
            in.stop();
        }
    }

    @Override public void shoot() { in.shoot(); }
    @Override public int ballCount() { return Math.max(0, in.getBallCount()); }
    @Override public int capacity() { return Math.max(1, IntakeConfig.maxBalls); }
}
