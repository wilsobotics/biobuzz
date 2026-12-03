package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.auto.ShotSolver;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;
import org.firstinspires.ftc.teamcode.perception.Angles;
import org.firstinspires.ftc.teamcode.perception.BallClass;
import org.firstinspires.ftc.teamcode.perception.BallTrackingSubsystem;
import org.firstinspires.ftc.teamcode.perception.CameraSubsystem;
import org.firstinspires.ftc.teamcode.perception.MapBall;
import org.firstinspires.ftc.teamcode.perception.PerceptionConfig;

import java.util.List;

/**
 * Match TeleOp: drive, intake, shooter and the ball camera, all on the robot's one Pinpoint pose.
 *
 * <h2>How the three subsystems fit together</h2>
 * <ul>
 *   <li>{@link TeleOpDriver} owns the Pinpoint and publishes the robot pose. Everything else reads
 *       that pose; nothing else talks to the odometry.</li>
 *   <li>{@link Shooter} holds a <em>field</em> yaw. While R2 is held the TeleOp feeds it a shot from
 *       {@link ShotSolver} (distance to the alliance's up CELL -> turret yaw, flywheel speed, hood
 *       angle). When R2 is released the shooter goes to {@link Shooter.State#OFF}, which parks the
 *       turret where the ball camera looks at the floor rather than leaving it pointed at the
 *       goal.</li>
 *   <li>{@link CameraSubsystem} + {@link BallTrackingSubsystem} fold each gated frame into a
 *       field-frame ball map. Frames are only trusted while the turret is parked
 *       ({@code setTurretCheck(shooter::atBallYaw)}), because a turret swung at the goal is not
 *       looking at the floor. That is the whole coupling: shoot -> turret leaves the ball angle ->
 *       the camera stops adding balls; stop shooting -> turret returns -> the map resumes.</li>
 * </ul>
 *
 * The driver gets the map as a HUD: nearest confirmed ball and its bearing from the robot's front,
 * so the driver can point the intake at it without looking away from the field.
 *
 * Controls are listed at the bottom of the file.
 */
@TeleOp(name = "Kindly rotate your wheels in accordance to my controller actions")
public class TeleOpController extends LinearOpMode {
    /** Which alliance this robot is on. Picks the start pose, the field frame and the goal. */
    private static final Alliance ALLIANCE = Alliance.RED;

    private static final double SPEED_CAP_NORMAL = 0.75;
    private static final double SPEED_CAP_FULL = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.5;

    private TeleOpDriver driveTrain;
    private Intake intaker;
    /** Never null after init, but may be unavailable: check isAvailable(). */
    private Shooter shooter;
    /** Null when the Limelight is not in the robot configuration. */
    private CameraSubsystem camera;
    private BallTrackingSubsystem tracking;

    private TeamFieldFrame frame;
    private Pose goal;
    /** The auto package has its own Alliance enum; this is the same choice in that type. */
    private org.firstinspires.ftc.teamcode.collect.Alliance goalAlliance;

    private boolean lastY = false;
    private boolean lastL1 = false;
    private boolean lastRightBumper = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    /** The driver's hood angle: D-pad up/down steps it, and every shot uses it. */
    private double hoodDeg = ShooterConfig.flowerHoodAngle;
    private boolean intakeOn = false;

    private boolean shooting = false;
    private double shotDistance = 0;
    private double shotFieldYaw = 0;
    /** Set when the camera or ball map threw mid-match; vision is then off until restart. */
    private String visionFault = "";

    @Override
    public void runOpMode() {
        frame = TeamFieldFrame.fromConfig();
        goalAlliance = ALLIANCE == Alliance.RED
                ? org.firstinspires.ftc.teamcode.collect.Alliance.RED
                : org.firstinspires.ftc.teamcode.collect.Alliance.BLUE;
        goal = ShotSolver.goal(goalAlliance, frame);

        // The legal start tile and heading from FieldMap. Do not substitute AutoRoute.start here:
        // that Pedro pose decodes to a point mid-field (about 1.4 m from START_RED), so it is the
        // auto's own convention, not a legal TeleOp placement.
        driveTrain = new TeleOpDriver(hardwareMap, telemetry, gamepad1);
        driveTrain.initialiseDriver(ALLIANCE);
        intaker = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        startVision();
        showInitHint();

        waitForStart();

        while (opModeIsActive()) {
            driveLoop();
            idle();
        }

        stopEverything();
    }

    /**
     * Brings the camera and the ball map up. Both are optional: without a Limelight the robot still
     * drives and shoots, it just cannot see loose balls.
     */
    private void startVision() {
        try {
            camera = new CameraSubsystem();
            camera.initialize(hardwareMap);
            // A frame is only a floor sighting if the turret was parked when the image was taken.
            camera.setTurretCheck(() -> shooter.isAvailable() && shooter.atBallYaw());
            tracking = new BallTrackingSubsystem(camera);
            tracking.initialize();
        } catch (RuntimeException e) {
            camera = null;
            tracking = null;
        }
    }

    private void showInitHint() {
        telemetry.addLine("Alliance: " + ALLIANCE
                + "   start pose: " + driveTrain.getPose());
        telemetry.addLine("Drive tuning: "
                + (driveTrain.isTuningLoadedFromStore() ? "saved values" : "source defaults"));
        telemetry.addLine("Intake: " + (intaker.isAvailable()
                ? (intaker.isSettingsLoadedFromStore() ? "saved values" : "source defaults")
                : "UNAVAILABLE - " + intaker.getFault()));
        telemetry.addLine("Shooter: " + (shooter.isAvailable()
                ? (shooter.hasTurret()
                        ? (shooter.isSettingsLoadedFromStore() ? "saved values" : "source defaults")
                        : "flywheel only - " + shooter.getFault())
                : "UNAVAILABLE - " + shooter.getFault()));
        telemetry.addLine("Camera: " + (camera == null ? "not found" : "ready"));
        telemetry.addLine("");
        telemetry.addLine("R2 hold = flywheel,  A hold = feed (door open),  B hold = spit out");
        telemetry.addLine("D-pad up/down = hood,  D-pad left/right hold = turret");
        telemetry.addLine("D-pad up = hood up, D-pad down = hood down");
        telemetry.addLine("R1 = intake,  L1 = hold brake,  Y = zero heading");
        telemetry.update();
    }

    // ------------------------------------------------------------------
    // Match loop
    // ------------------------------------------------------------------

    private void driveLoop() {
        long now = System.currentTimeMillis();
        double speedCap = gamepad1.left_trigger > TRIGGER_THRESHOLD
                ? SPEED_CAP_FULL : SPEED_CAP_NORMAL;

        // Y zeroes the field frame; L1 toggles the hold brake; R1 toggles the intake.
        boolean currentY = gamepad1.y;
        if (currentY && !lastY) {
            driveTrain.resetHeading();
        }
        lastY = currentY;

        boolean currentL1 = gamepad1.left_bumper;
        if (currentL1 && !lastL1) {
            driveTrain.toggleHoldBrake();
        }
        lastL1 = currentL1;

        boolean currentRightBumper = gamepad1.right_bumper;
        if (currentRightBumper && !lastRightBumper) {
            intakeOn = !intakeOn;
        }
        lastRightBumper = currentRightBumper;

        // One pose for the whole loop: the drive train already read the Pinpoint this iteration.
        Pose2D pose = driveTrain.getPose();
        double heading = driveTrain.getHeadingRadians();
        Pose robot = frame.toPedro(pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM), heading);

        updateCamera(now, robot);
        updateShooter(robot, heading);
        updateIntake();

        driveTrain.drive(speedCap);
        report(robot, heading);
        telemetry.update();
    }

    /**
     * Feeds the camera the pose at the instant the image will be stamped with, then lets it and the
     * map do their work. recordPose() before periodic() is what makes a frame's pose match the
     * image rather than lag a loop.
     */
    private void updateCamera(long now, Pose robot) {
        if (camera == null) {
            return;
        }
        try {
            camera.recordPose(now, robot);
            camera.periodic();
            tracking.periodic();
        } catch (RuntimeException e) {
            // A camera that fails mid-match must cost the robot its ball map, not the match.
            camera = null;
            tracking = null;
            visionFault = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    private void updateShooter(Pose robot, double heading) {
        // D-pad steps the hood, one step per press, whether or not the flywheel is running.
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        if (dpadUp && !lastDpadUp) {
            hoodDeg += ShooterConfig.teleopHoodStepDeg;
        }
        if (dpadDown && !lastDpadDown) {
            hoodDeg -= ShooterConfig.teleopHoodStepDeg;
        }
        lastDpadUp = dpadUp;
        lastDpadDown = dpadDown;
        double lo = Math.min(ShooterConfig.hoodLowerAngle, ShooterConfig.hoodUpperAngle);
        double hi = Math.max(ShooterConfig.hoodLowerAngle, ShooterConfig.hoodUpperAngle);
        hoodDeg = Math.max(lo, Math.min(hi, hoodDeg));

        if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
            // R2: flywheel on. Speed comes from the shot table by distance to our up CELL; the hood
            // is the driver's. Feeding is on A (see updateIntake).
            ShotSolver.Shot shot = ShotSolver.solve(robot, goal);
            shotDistance = shot.distanceIn;
            shotFieldYaw = Angles.wrap(heading + shot.turretYawRad);
            shooter.aimFieldYaw(shotFieldYaw, shot.flywheelTicksPerSec, hoodDeg);
            shooting = true;
        } else {
            shooter.setState(Shooter.State.OFF);
            shooting = false;
        }
        shooter.setHoodAngle(hoodDeg);
        // D-pad left/right turn the turret by hand while held; released, the automatic park/aim resumes.
        double turret = 0;
        if (gamepad1.dpad_right && !gamepad1.dpad_left) {
            turret = ShooterConfig.teleopTurretPower;
        } else if (gamepad1.dpad_left && !gamepad1.dpad_right) {
            turret = -ShooterConfig.teleopTurretPower;
        }
        shooter.setManualTurretPower(turret);
        shooter.loopShooter(heading);
    }

    private void updateIntake() {
        // The two rollers and the door are one mechanism with three modes. If more than one button is
        // held the order is A (feed) > B (spit out) > R1 (intake toggle), so it is never ambiguous.
        //   A held  - feed: door open, both rollers push the balls into the flywheel. No speed check.
        //   B held  - spit out: door shut, both rollers backwards.
        //   R1      - intake on/off (stays on until pressed again; A/B override it while held).
        if (gamepad1.a) {
            intaker.shoot();
        } else if (gamepad1.b) {
            intaker.reverse();
        } else if (intakeOn) {
            intaker.intake();
        } else {
            intaker.stop();
        }
        // The intake only moves hardware inside periodic(), so it runs every loop.
        intaker.periodic();
    }

    private void report(Pose robot, double heading) {
        telemetry.addData("Intake", intaker.getState() + "  balls " + intaker.getBallCount()
                + (intaker.isAvailable() ? "" : "  (" + intaker.getFault() + ")"));

        if (shooter.isAvailable()) {
            String turret = !shooter.hasTurret() ? "no turret" : "";
            turret = shooter.hasTurret() && !shooter.isTurretCalibrated()
                    ? "turret parked (uncalibrated)" : turret;
            telemetry.addData("Shooter", shooter.getState()
                    + String.format("  wheel %.0f  hood %.0f deg", shooter.getFlywheelVelocity(), hoodDeg)
                    + (turret.isEmpty()
                            ? String.format("  turret %.0f", shooter.getTurretPositionTicks())
                            : "  " + turret));
            if (shooting) {
                String range = Double.isNaN(shotDistance)
                        ? "preset" : String.format("%.0f in", shotDistance);
                telemetry.addData("Shot", String.format("%s, yaw %.0f deg, %s",
                        range, Math.toDegrees(shotFieldYaw),
                        shooter.ready() ? "READY" : "spinning up"));
            }
        } else {
            telemetry.addData("Shooter", "unavailable - " + shooter.getFault());
        }

        if (tracking == null) {
            telemetry.addData("Camera", visionFault.isEmpty() ? "not found" : "stopped - " + visionFault);
            return;
        }
        List<MapBall> targets = tracking.map().targets();
        telemetry.addData("Balls seen", tracking.map().size() + "  targets " + targets.size()
                + "  (" + camera.lastReject() + ")");
        MapBall nearest = null;
        double best = Double.MAX_VALUE;
        for (MapBall b : targets) {
            double d = b.distanceTo(robot.x(), robot.y());
            if (d < best) {
                best = d;
                nearest = b;
            }
        }
        if (nearest == null) {
            telemetry.addData("Nearest", "none - keep the turret parked to look for balls");
            return;
        }
        double bearing = Angles.wrap(Math.atan2(nearest.y() - robot.y(), nearest.x() - robot.x())
                - heading);
        telemetry.addData("Nearest", String.format("%s %.0f in, %+.0f deg from front",
                class_short(nearest.ballClass()), best, Math.toDegrees(bearing)));
    }

    private static String class_short(BallClass c) {
        return c == BallClass.POLLEN ? "pollen" : c == BallClass.RED_NECTAR ? "red" : "blue";
    }

    private void stopEverything() {
        driveTrain.setHoldBrake(false);
        driveTrain.stopMotors();
        intaker.stopMotors();
        intaker.stop();
        if (shooter != null) {
            shooter.endTest();
            shooter.setState(Shooter.State.OFF);
            shooter.stopMotors();
        }
    }
}

/*
 * Controls:
 * Y button - zero Field-centric drive heading (position is kept)
 * L2 Held more than half-way - removes the 0.75 "precision" speed cap and allows full speed
 * R2 Held - flywheel on (speed from the shot table by distance). Release to stop.
 * A Held - feed: door open and both intake rollers push the balls into the flywheel. No speed check:
 *          the driver decides when. Release closes the door.
 * B Held - spit out: both intake rollers backwards, door shut.
 * D-pad left / right Held - turn the turret by hand (ShooterConfig.teleopTurretPower)
 * Rollers: if several are held, A beats B beats R1.
 * D-pad up - hood up one step (ShooterConfig.teleopHoodStepDeg); D-pad down - hood down one step
 * R1 - Toggle the intake on and off
 * Left Joystick Y - Forwards and backwards movement
 * Left Joystick X - Left and Right Strafing
 * Right Joystick X - Rotation Clockwise and Counter-Clockwise
 * L1 - Hold Brake Toggle (Active Position Hold via Odometry); the right stick still turns while held
 *
 * The camera only counts balls while the turret is parked for ball watching, which is where it sits
 * whenever R2 is not held. The ball map and the turret aim both come from the same Pinpoint pose.
 * */
