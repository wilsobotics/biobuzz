package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.collect.CollectResult;

/** What the auto needs from parts other teams own. Robot adapters implement these; tests fake them. */
public final class AutoParts {
    private AutoParts() {
    }

    /** Flywheel, turret and hood. */
    public interface Shooter {
        /**
         * False when the mechanism is not on the robot. The sequencer then skips shots instead of
         * feeding a stopped flywheel. Defaults to true so existing fakes stay valid.
         */
        default boolean available() {
            return true;
        }

        /** Flywheel speed, ticks/s, or NaN when the mechanism cannot report it. */
        default double flywheelVelocity() {
            return Double.NaN;
        }

        /** Spin up and aim at this shot. Called every loop while shooting. */
        void aim(ShotSolver.Shot shot);

        /** Flywheel at speed and turret on target for the last aim(). */
        boolean ready();

        /** Between shots: turret back to the camera's ball yaw, flywheel at idle speed. */
        void idle();

        /** Turret is at the ball yaw, so the camera's ball frames can be trusted. */
        boolean atBallYaw();
    }

    public interface Intake {
        void intake();

        void stop();

        /** Door open + rollers pushing balls into the flywheel. */
        void shoot();

        int ballCount();

        int capacity();
    }

    /** One collect run (CollectBrain in the OpMode). */
    public interface Collector {
        void start(long nowMs);

        void update(long nowMs);

        boolean isDone();

        void stop();

        CollectResult result();
    }

    public interface CollectorFactory {
        Collector create();
    }
}
