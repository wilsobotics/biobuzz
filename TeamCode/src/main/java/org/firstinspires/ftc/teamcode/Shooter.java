package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flywheel, hood and turret.
 *
 * <h2>Why it takes a heading instead of a Follower</h2>
 * The turret holds a field angle, so it needs the robot's heading to know how far it has already
 * been turned. The merged branch took a Pedro {@code Follower} here, which cannot work: the follower
 * only exists inside the autonomous OpMode, and {@code RobotHooks.createFollower} is the one place
 * that owns it. A heading from {@link Localization} (through
 * {@link TeleOpDriver#getHeadingRadians()}) is available in every OpMode, so that is the only pose
 * input this class has.
 *
 * <h2>How the turret angle is expressed</h2>
 * Commands are <em>field</em> yaws: the direction the muzzle should point on the field. The encoder
 * is geared to the robot, so the global turret angle is
 * {@code encoder + heading * ticksPerRadian} and that is what the loop drives to
 * {@code fieldYaw * ticksPerRadian}. Turning the robot therefore makes the turret counter-rotate and
 * stay on the goal - which is what a turret is for.
 *
 * <h2>States</h2>
 * <ul>
 *   <li>{@link State#OFF} - flywheel stopped, turret parked so the ball camera looks where it was
 *       calibrated ({@link ShooterConfig#ballAimYawDeg}). This is the default, and it is what makes
 *       the vision subsystem usable: ball frames are only trusted while the turret is here.</li>
 *   <li>{@link State#AIM} - drive to the last {@link #aimFieldYaw} command. The TeleOp fills it from
 *       {@code ShotSolver}, the auto from its shot table.</li>
 *   <li>{@link State#FLOWER} / {@link State#FAILSAFE} - fixed presets, aimed where the turret was
 *       last pointed.</li>
 * </ul>
 *
 * <h2>Failure handling</h2>
 * The constructor never throws. A missing device makes the shooter unavailable ({@link #isAvailable()}
 * and {@link #getFault()}) and every method becomes a no-op, so a robot-configuration typo cannot
 * cost the match its drive train.
 */
public class Shooter {

    public enum State { OFF, AIM, FLOWER, FAILSAFE }

    // ---- hardware names: configuration, not tuning ----
    private static final String FLYWHEEL_MOTOR_NAME = "flywheel1";
    private static final String FLYWHEEL_MOTOR2_NAME = "flywheel2";
    private static final String TURRET_SERVO_NAME = "turret1";
    private static final String TURRET_SERVO2_NAME = "turret2";
    private static final String TURRET_SERVO3_NAME = "turret3";
    /**
     * TODO(robot): the turret needs its own encoder. The merged branch read "FrontLeft", a drive
     * motor, which both destroys that wheel's encoder and measures the wrong thing. Until a real
     * turret encoder exists in the robot configuration, the shooter reports itself unavailable
     * rather than silently steering on a drive wheel.
     */
    private static final String TURRET_ENCODER_NAME = "turretEncoder";
    private static final String HOOD_SERVO_NAME = "hood";

    private DcMotorEx flywheelMotor;
    private DcMotorEx flywheelMotor2;
    private CRServo turretServo;
    private CRServo turretServo2;
    private CRServo turretServo3;
    private DcMotorEx turretEncoder;
    private Servo hoodServo;

    private final PIDf flywheelPid = new PIDf();
    private final PIDf turretPid = new PIDf();

    private State state = State.OFF;
    private boolean available;
    /** False when the turret servos or its encoder are missing: the flywheel can still shoot. */
    private boolean turretAvailable;
    private String fault = "not initialised";
    private boolean settingsLoadedFromStore;

    /** Field yaw the turret should hold when aiming, radians CCW from +X. */
    private double aimFieldYawRad;
    /** Flywheel speed the rise states ask for, ticks/s. */
    private double aimVelocity;

    /** Test mode: the AutoTuner drives the hardware directly and steps the loop itself. */
    private boolean testMode;
    private double testFlywheelVelocity;

    private double lastHoodAngle = Double.NaN;
    private double manualTurretPower = 0;
    /** Turret target in encoder terms, updated every loop. Used by ready(). */
    private double lastEncoderTarget = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    /**
     * @param resetTurretEncoder true when the turret is known to be straight ahead at construction
     *                           (the autonomous sets up that way), so the count starts at zero.
     */
    public Shooter(HardwareMap hardwareMap, boolean resetTurretEncoder) {
        StringBuilder problems = new StringBuilder();
        flywheelMotor = lookup(hardwareMap, DcMotorEx.class, FLYWHEEL_MOTOR_NAME, problems);
        flywheelMotor2 = lookup(hardwareMap, DcMotorEx.class, FLYWHEEL_MOTOR2_NAME, problems);
        turretServo = lookup(hardwareMap, CRServo.class, TURRET_SERVO_NAME, problems);
        turretServo2 = lookup(hardwareMap, CRServo.class, TURRET_SERVO2_NAME, problems);
        turretServo3 = lookup(hardwareMap, CRServo.class, TURRET_SERVO3_NAME, problems);
        turretEncoder = lookup(hardwareMap, DcMotorEx.class, TURRET_ENCODER_NAME, problems);
        hoodServo = lookup(hardwareMap, Servo.class, HOOD_SERVO_NAME, problems);

        // The flywheel and the hood are what make this a shooter; the turret is an aim assist, so
        // a missing turret encoder must not take the whole mechanism down with it. A robot without
        // one still shoots the presets straight ahead.
        if (flywheelMotor == null || hoodServo == null) {
            available = false;
            fault = "robot configuration - " + problems;
            return;
        }
        turretAvailable = turretServo != null && turretServo2 != null && turretServo3 != null
                && turretEncoder != null;
        if (!turretAvailable) {
            // Name the missing devices rather than guessing: a missing second flywheel is not the
            // same problem as a missing turret, and the operator needs to know which to fix.
            fault = "turret unavailable, flywheel/hood working (" + problems + ")";
        } else if (problems.length() > 0) {
            fault = "turret working, optional device missing (" + problems + ")";
        }

        try {
            // Saved values from the last AutoTuner run, if there are any.
            settingsLoadedFromStore = TuneStore.loadShooter(hardwareMap.appContext);

            // Only the two required devices may be dereferenced here: a missing optional device
            // is null, and an NPE in this block would take the whole shooter down with it.
            flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            if (flywheelMotor2 != null) {
                flywheelMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                flywheelMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
                flywheelMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }

            if (turretEncoder != null) {
                turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                if (resetTurretEncoder) {
                    turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }

            available = true;
            if (turretAvailable) {
                fault = "";
            }
            initLoopShooter();
        } catch (RuntimeException e) {
            available = false;
            fault = "configuration - " + e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    /** Brings the loops up with the current {@link ShooterConfig} gains and parks the turret. */
    public void initLoopShooter() {
        if (!available) {
            return;
        }
        applyGains();
        state = State.OFF;
        stopMotors();
        lastHoodAngle = ShooterConfig.flowerHoodAngle;
        hoodServo.setPosition(hoodAngleToPos(lastHoodAngle));
    }

    private void applyGains() {
        flywheelPid.setGains(ShooterConfig.flywheelKp, ShooterConfig.flywheelKi,
                ShooterConfig.flywheelKd, ShooterConfig.flywheelKv, ShooterConfig.flywheelKa,
                ShooterConfig.flywheelKs);
        flywheelPid.setMaxI(ShooterConfig.flywheelMaxI);
        turretPid.setGains(ShooterConfig.turretKp, ShooterConfig.turretKi,
                ShooterConfig.turretKd, ShooterConfig.turretKv, 0.0, 0.0);
        turretPid.setMaxI(ShooterConfig.turretMaxI);
    }

    // ------------------------------------------------------------------
    // Controls
    // ------------------------------------------------------------------

    public void setState(State newState) {
        if (newState == state) {
            return;
        }
        state = newState;
        flywheelPid.reset();
        turretPid.reset();
    }

    public State getState() {
        return state;
    }

    /**
     * Aims the muzzle at a field yaw and spins the flywheel. Implies {@link State#AIM}; call it every
     * loop while shooting so the turret tracks as the robot turns.
     */
    public void aimFieldYaw(double fieldYawRad, double flywheelTicksPerSec, double hoodDeg) {
        aimFieldYawRad = fieldYawRad;
        aimVelocity = clampVelocity(flywheelTicksPerSec);
        state = State.AIM;
        applyHood(hoodDeg);
    }

    /** Fixed straight-ahead preset, aimed where the turret last pointed. */
    public void useFlower() {
        state = State.FLOWER;
        aimVelocity = clampVelocity(ShooterConfig.flowerFlywheelVelocity);
        applyHood(ShooterConfig.flowerHoodAngle);
    }

    public void useFailsafe() {
        state = State.FAILSAFE;
        aimVelocity = clampVelocity(ShooterConfig.failsafeFlywheelVelocity);
        applyHood(ShooterConfig.failsafeHoodAngle);
    }

    /**
     * Turret power from the driver, -1..1 (+ = the turret's positive direction). Non-zero overrides
     * the automatic aim/park every loop until it is set back to 0.
     */
    public void setManualTurretPower(double power) {
        manualTurretPower = power;
    }

    /** Moves the hood to this angle, clamped to the calibrated travel. Works in every state. */
    public void setHoodAngle(double hoodDeg) {
        double lo = Math.min(ShooterConfig.hoodLowerAngle, ShooterConfig.hoodUpperAngle);
        double hi = Math.max(ShooterConfig.hoodLowerAngle, ShooterConfig.hoodUpperAngle);
        applyHood(Math.max(lo, Math.min(hi, hoodDeg)));
    }

    /** The hood angle last written, in degrees (NaN before the first write). */
    public double getHoodAngle() {
        return lastHoodAngle;
    }

    private void applyHood(double hoodDeg) {
        if (!available || Math.abs(hoodDeg - lastHoodAngle) < 1e-6) {
            return;
        }
        lastHoodAngle = hoodDeg;
        hoodServo.setPosition(hoodAngleToPos(hoodDeg));
    }

    /** Maps a hood angle in degrees to a servo position, clamped to the servo's travel. */
    public double hoodAngleToPos(double angle) {
        double span = ShooterConfig.hoodUpperAngle - ShooterConfig.hoodLowerAngle;
        if (Math.abs(span) < 1e-9) {
            return ShooterConfig.hoodLowerPos;   // degenerate calibration: never divide by zero
        }
        double pos = ShooterConfig.hoodLowerPos
                + (angle - ShooterConfig.hoodLowerAngle)
                * (ShooterConfig.hoodUpperPos - ShooterConfig.hoodLowerPos) / span;
        return Math.max(0.0, Math.min(1.0, pos));
    }

    // ------------------------------------------------------------------
    // Per-loop
    // ------------------------------------------------------------------

    /**
     * The one call the OpMode makes every loop while the robot runs. Leaves the hardware alone while
     * the shooter is unavailable or a test is driving it.
     *
     * @param robotHeadingRad the robot's field heading, radians CCW from +X
     */
    public void loopShooter(double robotHeadingRad) {
        if (!available || testMode) {
            return;
        }
        applyGains();

        double targetVelocity;
        double targetFieldYaw;
        switch (state) {
            case FLOWER:
                targetVelocity = clampVelocity(ShooterConfig.flowerFlywheelVelocity);
                targetFieldYaw = aimFieldYawRad;
                break;
            case FAILSAFE:
                targetVelocity = clampVelocity(ShooterConfig.failsafeFlywheelVelocity);
                targetFieldYaw = aimFieldYawRad;
                break;
            case AIM:
                targetVelocity = clampVelocity(aimVelocity);
                targetFieldYaw = aimFieldYawRad;
                break;
            default:
                // OFF parks the turret where the ball camera was calibrated, which is a robot-
                // relative angle: the field angle that puts it there moves with the heading.
                targetVelocity = 0;
                targetFieldYaw = robotHeadingRad + Math.toRadians(ShooterConfig.ballAimYawDeg);
                break;
        }

        if (manualTurretPower != 0) {
            // The driver is turning the turret by hand (TeleOp D-pad left/right): that wins.
            setTurretPower(clampUnit(manualTurretPower));
        } else if (turretAiming()) {
            lastEncoderTarget = clampTicks(targetFieldYaw * ShooterConfig.turretRadiansToTicks)
                    - robotHeadingRad * ShooterConfig.turretRadiansToTicks;
            double turretOutput =
                    turretPid.output(turretEncoder.getCurrentPosition(), lastEncoderTarget);
            setTurretPower(clampTurretPower(turretOutput));
        } else {
            // No encoder, or no measured ticks-per-radian: leave the turret parked. Driving it on
            // the placeholder would make the heading term walk it off the camera angle all match.
            writeTurret(0);
        }

        if (targetVelocity <= 0) {
            setFlywheelPower(0);
        } else {
            setFlywheelPower(clampUnit(flywheelPid.output(flywheelMotor.getVelocity(), targetVelocity)));
        }
    }

    /** True when the flywheel and the turret are both at the last commanded target. */
    public boolean ready() {
        if (!available) {
            return false;
        }
        double target = state == State.FLOWER ? ShooterConfig.flowerFlywheelVelocity
                : state == State.FAILSAFE ? ShooterConfig.failsafeFlywheelVelocity
                : aimVelocity;
        if (target <= 0) {
            return false;
        }
        // A flywheel-only robot has no turret to wait for; requiring an encoder target here would
        // make ready() permanently false and the intake would never feed.
        return Math.abs(flywheelMotor.getVelocity() - target) <= ShooterConfig.flywheelTolerance
                && turretOnTarget();
    }

    private boolean turretOnTarget() {
        if (!turretAiming()) {
            return true;
        }
        if (Double.isNaN(lastEncoderTarget)) {
            return false;   // no loop has run since construction
        }
        return Math.abs(turretEncoder.getCurrentPosition() - lastEncoderTarget)
                <= toleranceTicks();
    }

    /** The tolerance in encoder ticks, derived from the yaw tolerance in degrees. */
    private static double toleranceTicks() {
        return Math.toRadians(ShooterConfig.turretToleranceDeg)
                * ShooterConfig.turretRadiansToTicks;
    }

    /** False when the turret has no encoder or servos: aiming is then not possible. */
    public boolean hasTurret() {
        return turretAvailable;
    }

    /**
     * True only when a human has measured the turret's ticks-per-radian and said so. Until then the
     * turret stays where it is and shots use the fixed presets, because driving it on the shipped
     * placeholder would make the heading term walk it off the camera angle.
     */
    public boolean isTurretCalibrated() {
        return ShooterConfig.turretCalibrated;
    }

    private boolean turretAiming() {
        return turretAvailable && isTurretCalibrated();
    }

    /** True when the turret is parked where the ball camera was calibrated. */
    public boolean atBallYaw() {
        if (!available) {
            return false;
        }
        if (!turretAiming()) {
            // A parked turret cannot have swung away from the ball angle, so the frame is usable.
            return true;
        }
        double want = Math.toRadians(ShooterConfig.ballAimYawDeg) * ShooterConfig.turretRadiansToTicks;
        return Math.abs(turretEncoder.getCurrentPosition() - want) <= toleranceTicks();
    }

    // ------------------------------------------------------------------
    // Direct hardware access: the AutoTuner's test hooks
    // ------------------------------------------------------------------

    /** Enters test mode: loopShooter() stops touching the hardware. */
    public void beginTest() {
        testMode = true;
    }

    public void endTest() {
        testMode = false;
    }

    public void setTestFlywheelPower(double power) {
        if (available) {
            setFlywheelPower(clampUnit(power));
        }
    }

    /** Raw turret power, before the learned direction is applied, so the tuner can learn it. */
    public void setTestTurretPower(double power) {
        if (turretAvailable) {
            writeTurret(clampUnit(power));
        }
    }

    public void setTestVelocity(double ticksPerSec) {
        testFlywheelVelocity = ticksPerSec;
        applyGains();
    }

    /** One iteration of the velocity loop, for the AutoTuner's gain sweep. */
    public void testStep() {
        if (!available) {
            return;
        }
        applyGains();
        setFlywheelPower(clampUnit(flywheelPid.output(flywheelMotor.getVelocity(), testFlywheelVelocity)));
    }

    public double getFlywheelVelocity() {
        return available ? flywheelMotor.getVelocity() : 0;
    }

    public double getTurretPositionTicks() {
        return available && turretAvailable ? turretEncoder.getCurrentPosition() : 0;
    }

    public void stopMotors() {
        if (!available) {
            return;
        }
        setFlywheelPower(0);
        writeTurret(0);
    }

    public boolean isAvailable() {
        return available;
    }

    public String getFault() {
        return fault;
    }

    public boolean isSettingsLoadedFromStore() {
        return settingsLoadedFromStore;
    }

    public boolean saveSettings() {
        return TuneStore.saveShooter();
    }

    // ------------------------------------------------------------------
    // Inside stuff
    // ------------------------------------------------------------------

    private void setFlywheelPower(double power) {
        flywheelMotor.setPower(power);
        if (flywheelMotor2 != null) {
            flywheelMotor2.setPower(power);
        }
    }

    private void setTurretPower(double power) {
        writeTurret(ShooterConfig.turretReversed ? -power : power);
    }

    /** Clamp to the travel the servos are allowed, then lift to the friction floor. */
    private double clampTurretPower(double power) {
        double capped = clampUnit(power) * ShooterConfig.turretMaxPower;
        double min = ShooterConfig.turretMinPower;
        if (min <= 0 || Math.abs(capped) >= min) {
            return capped;
        }
        return Math.signum(capped) * min;
    }

    private double clampUnit(double power) {
        return Math.max(-1.0, Math.min(1.0, power));
    }

    private double clampTicks(double ticks) {
        double limit = ShooterConfig.turretWrapTicks;
        return Math.max(-limit, Math.min(limit, ticks));
    }

    private double clampVelocity(double ticksPerSec) {
        return Math.max(0, Math.min(ShooterConfig.flywheelMaxVelocity, ticksPerSec));
    }

    private void writeTurret(double power) {
        if (turretServo == null || turretServo2 == null || turretServo3 == null) {
            return;
        }
        turretServo.setPower(power);
        turretServo2.setPower(power);
        turretServo3.setPower(power);
    }

    private static <T> T lookup(HardwareMap hardwareMap, Class<T> type, String name,
                                StringBuilder problems) {
        try {
            return hardwareMap.get(type, name);
        } catch (RuntimeException e) {
            if (problems.length() > 0) {
                problems.append("; ");
            }
            problems.append('"').append(name).append("\" not found");
            return null;
        }
    }
}
