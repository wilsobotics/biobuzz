package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Shooter;
import org.firstinspires.ftc.teamcode.perception.Angles;

/**
 * The auto's adapter over the shooter team's {@link Shooter}.
 *
 * The auto plans shots in the robot frame ({@link ShotSolver} gives a turret yaw relative to the
 * robot's front), while the turret holds a field angle. {@link #tick} is where the two meet: the
 * OpMode hands it the current heading every loop, exactly like the TeleOp does, so the turret
 * tracks the goal while the robot settles and the camera gate keeps working when it does not.
 *
 * The hardware access, gains and failure handling all live in {@link Shooter}; this class only
 * translates a {@link ShotSolver.Shot} into an aim.
 */
public final class RobotShooter implements AutoParts.Shooter {
    private final Shooter shooter;

    private double aimYawRelative;
    private double aimVelocity;
    private double aimHoodDeg;
    private boolean aiming;

    public RobotShooter(HardwareMap hardwareMap) {
        // The auto starts with the turret straight ahead, so its encoder starts at zero.
        shooter = new Shooter(hardwareMap, true);
    }

    @Override
    public boolean available() {
        return shooter.isAvailable();
    }

    @Override
    public void aim(ShotSolver.Shot shot) {
        aimYawRelative = shot.turretYawRad;
        aimVelocity = shot.flywheelTicksPerSec;
        aimHoodDeg = shot.hoodDeg;
        aiming = true;
    }

    @Override
    public boolean ready() {
        return shooter.isAvailable() && shooter.ready();
    }

    @Override
    public double flywheelVelocity() {
        return shooter.isAvailable() ? shooter.getFlywheelVelocity() : 0;
    }

    @Override
    public void idle() {
        aiming = false;
    }

    @Override
    public boolean atBallYaw() {
        // A turret that cannot move is wherever it was left, so the camera angle is assumed: that
        // keeps ball tracking alive on a robot whose shooter is not configured yet.
        return !shooter.isAvailable() || shooter.atBallYaw();
    }

    /**
     * Runs the shooter for this loop. Call every loop with the current robot heading, before the
     * sequencer reads {@link #ready()}.
     */
    public void tick(double robotHeadingRad) {
        if (!shooter.isAvailable()) {
            return;
        }
        if (aiming) {
            shooter.aimFieldYaw(Angles.wrap(robotHeadingRad + aimYawRelative), aimVelocity,
                    aimHoodDeg);
        } else {
            // Not shooting: park the turret where the ball camera can see the floor.
            shooter.setState(Shooter.State.OFF);
        }
        shooter.loopShooter(robotHeadingRad);
    }

    public void stop() {
        shooter.endTest();
        shooter.setState(Shooter.State.OFF);
        shooter.stopMotors();
    }
}
