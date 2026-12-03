package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.collect.FieldFrame;
import org.firstinspires.ftc.teamcode.debug.FieldDrawer;
import org.firstinspires.ftc.teamcode.perception.BallTrackingSubsystem;
import org.firstinspires.ftc.teamcode.perception.CameraFrame;
import org.firstinspires.ftc.teamcode.perception.CameraSubsystem;
import org.firstinspires.ftc.teamcode.perception.MapBall;

import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Camera + ball map with no follower and no driving: the pose comes from the Pinpoint, so push
 * the robot by hand and watch the map on FTC Dashboard. Checks the model, the camera mount numbers
 * and the projection before Pedro exists.
 *
 * Put the robot at PerceptionTests.START_* before init. The turret is not powered here: hold it at
 * the ball-watching angle (PerceptionConfig.TURRET_BALL_YAW_DEG). Y = clear the map.
 */
@TeleOp(name = "Ball Tracking Test", group = "Perception")
public final class BallTrackingTest extends NextFTCOpMode {
    private final CameraSubsystem camera = new CameraSubsystem();
    private final BallTrackingSubsystem tracking = new BallTrackingSubsystem(camera);
    private PinpointPoseFeed pose;
    private boolean lastY;

    public BallTrackingTest() {
        addComponents(new SubsystemComponent(camera, tracking));
    }

    @Override
    public void onInit() {
        pose = new PinpointPoseFeed(hardwareMap, telemetry);
        pose.start(new Pose(PerceptionTestConfig.START_X, PerceptionTestConfig.START_Y,
                Math.toRadians(PerceptionTestConfig.START_HEADING_DEG)));
    }

    @Override
    public void onWaitForStart() {
        feedPose();
        report();
    }

    @Override
    public void onUpdate() {
        feedPose();
        if (gamepad1.y && !lastY) {
            tracking.map().clear();
        }
        lastY = gamepad1.y;
        report();
    }

    private void feedPose() {
        Pose p = pose.update();
        camera.recordPose(System.currentTimeMillis(), p);
    }

    private void report() {
        Pose p = pose.pose();
        TelemetryPacket packet = new TelemetryPacket();
        FieldDrawer.draw(packet.fieldOverlay(), p, tracking.map(), null, FieldFrame.fromConfig());
        packet.put("balls", tracking.map().size());
        packet.put("targets", tracking.map().targets().size());
        packet.put("frame reject", String.valueOf(camera.lastReject()));
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        CameraFrame f = camera.latestFrame();
        telemetry.addData("Pinpoint", pose.status());
        telemetry.addData("Pose (Pedro)", "x %.1f  y %.1f  h %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Camera mode", camera.mode());
        telemetry.addData("Frame reject", camera.lastReject());
        telemetry.addData("Last frame", f == null ? "none" : f.balls.size() + " balls detected");
        telemetry.addData("Map", "%d balls, %d targets, %d hints",
                tracking.map().size(), tracking.map().targets().size(), tracking.map().hints().size());
        for (MapBall b : tracking.map().all()) {
            telemetry.addLine(String.format("  #%d %s  (%.1f, %.1f)  sigma %.1f  seen %d%s",
                    b.id(), b.ballClass(), b.x(), b.y(), b.sigma(), b.seenCount(),
                    b.isTarget() ? "  TARGET" : b.isHint() ? "  hint" : ""));
        }
        telemetry.addLine("Y = clear map");
        telemetry.update();
    }
}
