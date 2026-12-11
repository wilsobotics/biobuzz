package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class VatsalAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.3698, 132.8635, 270);
    private final Pose shootpreload = poseFactory.of(84.0358, 132.9297, 270);
    private final Pose firstflower = poseFactory.of(126.7339, 93.8137, 0.8992);
    private final Pose firstflowerControl1 = poseFactory.of(94.943, 93.3147, 0);
    private final Pose point3 = poseFactory.of(119.2081, 94.0522, 0);
    private final Pose shoot = poseFactory.of(94.3126, 25.3926, -89.1339);
    private final Pose shootControl1 = poseFactory.of(121.3461, 57.702, 0);
    private final Pose shootControl2 = poseFactory.of(109.2241, 49.4662, 0);
    private final Pose shootControl3 = poseFactory.of(91.9203, 38.2699, 0);
    private final Pose shootControl4 = poseFactory.of(94.276, 27.8098, 0);
    private final Pose point5 = poseFactory.of(94.2764, 9.7071, -90.132);
    private final Pose shoot_2 = poseFactory.of(94.1801, 25.3583, 270);
    private final Pose intakeshootweaver = poseFactory.of(82.4524, 115.8526, 87.0656);
    private final Pose intakeshootweaverControl1 = poseFactory.of(78.3757, 36.322, 0);
    private final Pose gardenintakelineup = poseFactory.of(133.1724, 133.1453, 90);
    private final Pose gardenintakelineupControl1 = poseFactory.of(131.3034, 106.3168, 0);
    private final Pose shoot_3 = poseFactory.of(82.2328, 120.7253, 90);
    private final Pose point10 = poseFactory.of(124.9332, 48.9413, 93.0091);
    private final Pose point10Control1 = poseFactory.of(122.2665, 99.6705, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shootpreload()),
                follow(follower, firstflower()),
                follow(follower, path3()),
                follow(follower, shoot()),
                follow(follower, path5()),
                follow(follower, shoot_2()),
                follow(follower, intakeshootweaver()),
                follow(follower, gardenintakelineup()),
                follow(follower, shoot_3()),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path shootpreload() {
        return Paths.line(start, shootpreload).linear(start, shootpreload);
    }

    public Path firstflower() {
        return Paths.curve(shootpreload, firstflowerControl1, firstflower).tangent();
    }

    public Path path3() {
        return Paths.line(firstflower, point3).constant(point3);
    }

    public Path shoot() {
        return Paths.curve(point3, shootControl1, shootControl2, shootControl3, shootControl4, shoot).tangent();
    }

    public Path path5() {
        return Paths.line(shoot, point5).tangent();
    }

    public Path shoot_2() {
        return Paths.line(point5, shoot_2).constant(shoot_2);
    }

    public Path intakeshootweaver() {
        return Paths.curve(shoot_2, intakeshootweaverControl1, intakeshootweaver).tangent();
    }

    public Path gardenintakelineup() {
        return Paths.curve(intakeshootweaver, gardenintakelineupControl1, gardenintakelineup).constant(gardenintakelineup);
    }

    public Path shoot_3() {
        return Paths.line(gardenintakelineup, shoot_3).constant(shoot_3);
    }

    public Path path10() {
        return Paths.curve(shoot_3, point10Control1, point10).reverseTangent();
    }
}
