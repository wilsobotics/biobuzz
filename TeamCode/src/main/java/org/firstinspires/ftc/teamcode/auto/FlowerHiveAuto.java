package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.collect.Alliance;
import org.firstinspires.ftc.teamcode.collect.CollectBrain;
import org.firstinspires.ftc.teamcode.collect.CollectRequest;
import org.firstinspires.ftc.teamcode.collect.CollectResult;
import org.firstinspires.ftc.teamcode.collect.FieldFrame;
import org.firstinspires.ftc.teamcode.collect.ObstacleProvider;
import org.firstinspires.ftc.teamcode.collect.PedroPathFollower;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;
import org.firstinspires.ftc.teamcode.debug.FieldDrawer;
import org.firstinspires.ftc.teamcode.opmodes.RobotHooks;
import org.firstinspires.ftc.teamcode.opmodes.RobotIntakeStatus;
import org.firstinspires.ftc.teamcode.perception.BallClass;
import org.firstinspires.ftc.teamcode.perception.BallTrackingSubsystem;
import org.firstinspires.ftc.teamcode.perception.CameraMode;
import org.firstinspires.ftc.teamcode.perception.CameraSubsystem;

import java.util.Collections;
import java.util.List;

import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * The match auto: the drivetrain team's route (preload shot, both FLOWERs, GARDEN, shots between)
 * with hardcoded phases, then the tip game (Weaver collect of pollen on our half -> shoot) while time
 * is left, then park. No shoot-on-the-move. Init: D-pad up = alliance. Needs the Pedro follower
 * ({@link RobotHooks#createFollower}).
 */
@Autonomous(name = "Flower Hive Auto", group = "Auto", preselectTeleOp = "")
public final class FlowerHiveAuto extends NextFTCOpMode {
    private final CameraSubsystem camera = new CameraSubsystem();
    private final BallTrackingSubsystem tracking = new BallTrackingSubsystem(camera);
    private Follower follower;
    private PedroPathFollower path;
    private Intake intakeHw;
    private RobotIntake intake;
    private RobotShooter shooter;
    private Alliance alliance = Alliance.RED;
    private boolean lastUp;
    private AutoSequencer auto;
    private CollectBrain brain;

    public FlowerHiveAuto() {
        addComponents(new SubsystemComponent(camera, tracking));
    }

    @Override
    public void onInit() {
        follower = RobotHooks.createFollower(hardwareMap);
        path = new PedroPathFollower(follower);
        intakeHw = new Intake(hardwareMap);
        intake = new RobotIntake(intakeHw);
        shooter = new RobotShooter(hardwareMap);
        camera.setTurretCheck(() -> shooter.atBallYaw());
        follower.setPose(AutoRoute.start(alliance));
    }

    @Override
    public void onWaitForStart() {
        if (gamepad1.dpad_up && !lastUp) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            follower.setPose(AutoRoute.start(alliance));
        }
        lastUp = gamepad1.dpad_up;
        follower.update();
        camera.recordPose(System.currentTimeMillis(), follower.pose());
        shooter.tick(follower.pose().heading());
        telemetry.addData("Alliance (dpad up)", alliance);
        telemetry.addData("Put the robot at", fmt(AutoRoute.start(alliance)));
        telemetry.addData("Pose", fmt(follower.pose()));
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        Pose goal = ShotSolver.goal(alliance, TeamFieldFrame.fromConfig());
        final RobotIntakeStatus status = new RobotIntakeStatus(intakeHw);
        final CollectRequest req = CollectRequest.builder(alliance, true)
                .classes(BallClass.POLLEN)
                .endWhenFull(true)
                .timeoutSec(AutoConfig.TIP_COLLECT_SEC)
                .build();
        final List<ObstacleProvider> robots = Collections.emptyList();   // no robot detection yet
        auto = new AutoSequencer(alliance, goal, path, shooter, intake, () -> {
            brain = new CollectBrain(req, tracking.map(), path, status, FieldFrame.fromConfig(), robots);
            return new AutoParts.Collector() {
                @Override public void start(long now) { camera.setMode(CameraMode.BALL); brain.start(now); }
                @Override public void update(long now) { brain.update(now); }
                @Override public boolean isDone() { return brain.isDone(); }
                @Override public void stop() { brain.stop(); }
                @Override public CollectResult result() { return brain.result(); }
            };
        });
        camera.setMode(CameraMode.BALL);
        auto.start(System.currentTimeMillis());
    }

    @Override
    public void onUpdate() {
        long now = System.currentTimeMillis();
        follower.update();
        camera.recordPose(now, follower.pose());
        // Run the shooter before the sequencer, so ready() this loop reflects this loop's aim.
        shooter.tick(follower.pose().heading());
        auto.update(now);
        intakeHw.periodic();

        TelemetryPacket packet = new TelemetryPacket();
        boolean collecting = auto.phase() == AutoSequencer.Phase.COLLECT;
        FieldDrawer.draw(packet.fieldOverlay(), follower.pose(), tracking.map(),
                collecting ? brain : null, FieldFrame.fromConfig());
        packet.put("phase", auto.phase().name());
        packet.put("leg", auto.leg() == null ? "-" : auto.leg().name);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        telemetry.addData("Time left", "%.1f s", auto.remainingSec(now));
        telemetry.addData("Phase", auto.phase());
        telemetry.addData("Leg", auto.leg() == null ? "-" : auto.leg().name);
        telemetry.addData("Balls", intake.ballCount());
        telemetry.addData("Shots", auto.shots());
        List<String> log = auto.log();
        for (int i = Math.max(0, log.size() - 6); i < log.size(); i++) {
            telemetry.addLine(log.get(i));
        }
        telemetry.update();
    }

    @Override
    public void onStop() {
        if (auto != null) {
            auto.stop();
        }
        if (shooter != null) {
            shooter.stop();
        }
        if (intakeHw != null) {
            intakeHw.stop();
            intakeHw.periodic();
        }
    }

    private static String fmt(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
