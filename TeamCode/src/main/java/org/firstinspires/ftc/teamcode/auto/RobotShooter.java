package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Shooter;
import org.firstinspires.ftc.teamcode.perception.PerceptionConfig;

/**
 * The auto's shooter adapter over the shooter team's {@link Shooter} hardware. Their
 * {@code loopShooter} aims through {@code Sotm}, which is still a stub, and their PIDF gains are 0,
 * so this drives the same motors directly: the motors' built-in velocity control for the flywheel,
 * a P loop on the turret encoder, and their hood mapping. Swap in their loop once it is tuned.
 */
public final class RobotShooter implements AutoParts.Shooter {
    private final Shooter s;
    private double targetTicks;
    private double targetVelocity;

    public RobotShooter(HardwareMap hw) {
        s = new Shooter(hw, true);   // auto starts with the turret straight: zero its encoder
        // STOP_AND_RESET_ENCODER holds the count at 0 until the mode changes.
        s.turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void aim(ShotSolver.Shot shot) {
        setTurret(shot.turretYawRad);
        setFlywheel(shot.flywheelTicksPerSec);
        s.hoodServo.setPosition(clamp01(s.hood_angle_to_pos(shot.hoodDeg)));
    }

    @Override
    public boolean ready() {
        double v = s.flywheelMotor.getVelocity();
        double tolTicks = Math.toRadians(AutoConfig.TURRET_TOL_DEG) * AutoConfig.TURRET_TICKS_PER_RAD;
        return targetVelocity > 0
                && Math.abs(v - targetVelocity) <= AutoConfig.FLYWHEEL_TOL_TICKS_PER_SEC
                && Math.abs(turretTicks() - targetTicks) <= tolTicks;
    }

    @Override
    public void idle() {
        setTurret(Math.toRadians(PerceptionConfig.TURRET_BALL_YAW_DEG));
        setFlywheel(AutoConfig.IDLE_FLYWHEEL_TICKS_PER_SEC);
    }

    @Override
    public boolean atBallYaw() {
        double want = Math.toRadians(PerceptionConfig.TURRET_BALL_YAW_DEG) * AutoConfig.TURRET_TICKS_PER_RAD;
        double tol = Math.toRadians(AutoConfig.TURRET_TOL_DEG) * AutoConfig.TURRET_TICKS_PER_RAD;
        return Math.abs(turretTicks() - want) <= tol;
    }

    public void stop() {
        s.setFlywheelPower(0.0);
        s.setTurretPower(0.0);
    }

    private void setTurret(double yawRad) {
        double lim = AutoConfig.TURRET_LIMIT_TICKS;
        targetTicks = Math.max(-lim, Math.min(lim, yawRad * AutoConfig.TURRET_TICKS_PER_RAD));
        double p = AutoConfig.TURRET_KP * (targetTicks - turretTicks());
        double max = AutoConfig.TURRET_MAX_POWER;
        s.setTurretPower(Math.max(-max, Math.min(max, p)));
    }

    private void setFlywheel(double ticksPerSec) {
        targetVelocity = ticksPerSec;
        s.flywheelMotor.setVelocity(ticksPerSec);
        s.flywheelMotor2.setVelocity(ticksPerSec);
    }

    private double turretTicks() {
        return s.turretEncoder.getCurrentPosition();
    }

    private static double clamp01(double v) {
        return Math.max(0, Math.min(1, v));
    }
}
