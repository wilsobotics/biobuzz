package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.collect.Alliance;
import org.firstinspires.ftc.teamcode.collect.AllowedArea;
import org.firstinspires.ftc.teamcode.collect.CollectConfig;
import org.firstinspires.ftc.teamcode.collect.CollectPlanner;
import org.firstinspires.ftc.teamcode.collect.CollectRequest;
import org.firstinspires.ftc.teamcode.collect.FieldFrame;
import org.firstinspires.ftc.teamcode.collect.ObstacleProvider;
import org.firstinspires.ftc.teamcode.debug.FieldDrawer;
import org.firstinspires.ftc.teamcode.perception.BallClass;
import org.firstinspires.ftc.teamcode.perception.BallMap;
import org.firstinspires.ftc.teamcode.perception.BallTrackingSubsystem;
import org.firstinspires.ftc.teamcode.perception.CameraSubsystem;
import org.firstinspires.ftc.teamcode.perception.MapBall;
import org.firstinspires.ftc.teamcode.perception.Sighting;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;

import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Plans a Weaver collect route and draws it on FTC Dashboard, without driving. Checks target
 * choice, visiting order, obstacles and the AUTO midline barrier before there is a follower.
 *
 * Init: D-pad up = alliance, D-pad right = ball source (DEMO balls from PerceptionTests.DEMO_BALLS,
 * or LIVE from the camera). Run: A = plan from where the robot is now. Pose comes from the Pinpoint
 * (push the robot) unless PerceptionTests.USE_PINPOINT is off. Pollen only, AUTO rules.
 */
@TeleOp(name = "Weaver Plan Test", group = "Perception")
public final class WeaverPlanTest extends NextFTCOpMode {
    private enum Source { DEMO, LIVE }

    private final CameraSubsystem camera = new CameraSubsystem();
    private final BallTrackingSubsystem tracking = new BallTrackingSubsystem(camera);
    private final BallMap demo = new BallMap();
    private PinpointPoseFeed pinpoint;
    private Alliance alliance = Alliance.RED;
    private Source source = Source.DEMO;
    private boolean lastUp, lastRight, lastA;

    private CollectPlanner.Plan plan;
    private List<MapBall> chosen = Collections.emptyList();
    private String error = "";
    private long planMs;

    public WeaverPlanTest() {
        addComponents(new SubsystemComponent(camera, tracking));
    }

    @Override
    public void onInit() {
        if (PerceptionTestConfig.USE_PINPOINT) {
            pinpoint = new PinpointPoseFeed(hardwareMap, telemetry);
            pinpoint.start(startPose());
        }
        seedDemo();
    }

    @Override
    public void onWaitForStart() {
        Pose robot = robotPose();
        if (gamepad1.dpad_up && !lastUp) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        }
        if (gamepad1.dpad_right && !lastRight) {
            source = source == Source.DEMO ? Source.LIVE : Source.DEMO;
        }
        lastUp = gamepad1.dpad_up;
        lastRight = gamepad1.dpad_right;
        telemetry.addData("Alliance (dpad up)", alliance);
        telemetry.addData("Ball source (dpad right)", source);
        report(robot);
    }

    @Override
    public void onUpdate() {
        Pose robot = robotPose();
        if (gamepad1.a && !lastA) {
            plan(robot);
        }
        lastA = gamepad1.a;
        report(robot);
    }

    private void plan(Pose robot) {
        long t0 = System.nanoTime();
        FieldFrame frame = FieldFrame.fromConfig();
        CollectRequest req = CollectRequest.builder(alliance, true).classes(BallClass.POLLEN).build();
        AllowedArea area = new AllowedArea(req, frame);
        CollectPlanner planner = new CollectPlanner(frame);
        CollectPlanner.applyWeaverConfig();
        chosen = planner.chooseTargets(robot, map().all(), req, area, CollectConfig.INTAKE_CAPACITY,
                new HashSet<Integer>());
        plan = planner.plan(robot, chosen, planner.obstacles(robot, area,
                Collections.<ObstacleProvider>emptyList()));
        error = plan == null ? planner.lastError() : "";
        planMs = (System.nanoTime() - t0) / 1_000_000;
    }

    private void report(Pose robot) {
        TelemetryPacket packet = new TelemetryPacket();
        FieldDrawer.draw(packet.fieldOverlay(), robot, map(), null, FieldFrame.fromConfig());
        if (plan != null) {
            FieldDrawer.drawPreview(packet.fieldOverlay(), plan.preview);
            FieldDrawer.drawOrder(packet.fieldOverlay(), plan.targets);
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        telemetry.addData("Pose (Pedro)", "x %.1f  y %.1f  h %.0f deg", robot.x(), robot.y(),
                Math.toDegrees(robot.heading()));
        telemetry.addData("Balls in map", "%d (%s)", map().size(), source);
        telemetry.addData("Chosen", chosen.size());
        if (plan != null) {
            telemetry.addData("Plan", "%d targets in %d ms", plan.targets.size(), planMs);
            for (int i = 0; i < plan.targets.size(); i++) {
                MapBall b = plan.targets.get(i);
                telemetry.addLine(String.format("  %d. #%d (%.1f, %.1f)", i + 1, b.id(), b.x(), b.y()));
            }
        } else if (!error.isEmpty()) {
            telemetry.addData("Plan failed", error);
        }
        telemetry.addLine("A = plan from here");
        telemetry.update();
    }

    private BallMap map() {
        return source == Source.DEMO ? demo : tracking.map();
    }

    private Pose robotPose() {
        if (pinpoint == null) {
            return startPose();
        }
        Pose p = pinpoint.update();
        camera.recordPose(System.currentTimeMillis(), p);
        return p;
    }

    private static Pose startPose() {
        return new Pose(PerceptionTestConfig.START_X, PerceptionTestConfig.START_Y,
                Math.toRadians(PerceptionTestConfig.START_HEADING_DEG));
    }

    /** Confirmed pollen at each DEMO_BALLS point (two updates, as a real ball needs). */
    private void seedDemo() {
        ArrayList<Sighting> ss = new ArrayList<Sighting>();
        for (double[] xy : parsePoints(PerceptionTestConfig.DEMO_BALLS)) {
            ss.add(new Sighting(BallClass.POLLEN, xy[0], xy[1], 30, 1.0, 0.9, false));
        }
        demo.clear();
        demo.update(0, null, null, ss);
        demo.update(10, null, null, ss);
    }

    /** "x,y;x,y" -> points; malformed entries are skipped. */
    static List<double[]> parsePoints(String s) {
        ArrayList<double[]> out = new ArrayList<double[]>();
        if (s == null) {
            return out;
        }
        for (String part : s.split(";")) {
            String[] xy = part.trim().split(",");
            if (xy.length != 2) {
                continue;
            }
            try {
                out.add(new double[]{Double.parseDouble(xy[0].trim()), Double.parseDouble(xy[1].trim())});
            } catch (NumberFormatException e) {
                // skip it
            }
        }
        return out;
    }
}
