package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.FieldMap;
import org.firstinspires.ftc.teamcode.Localization;
import org.firstinspires.ftc.teamcode.collect.TeamFieldFrame;

/**
 * The robot pose straight from the team's Pinpoint ({@link Localization}), in the Pedro frame.
 * Stands in for the Pedro follower in OpModes that do not drive: push the robot by hand.
 */
public final class PinpointPoseFeed {
    private final Localization localization;
    private final TeamFieldFrame frame = TeamFieldFrame.fromConfig();

    public PinpointPoseFeed(HardwareMap hw, Telemetry telemetry) {
        localization = new Localization(hw, telemetry);
    }

    /** Brings the Pinpoint up and anchors it at a Pedro pose. */
    public void start(Pose pedroStart) {
        double[] t = frame.toTeam(pedroStart);
        localization.initialise(FieldMap.pose(t[0], t[1], t[2]), false);
    }

    /** Reads the Pinpoint (one bus read) and returns the pose in the Pedro frame. */
    public Pose update() {
        localization.update();
        return pose();
    }

    /** Last pose read, Pedro frame. */
    public Pose pose() {
        Pose2D p = localization.getPose();
        return frame.toPedro(p.getX(DistanceUnit.MM), p.getY(DistanceUnit.MM), p.getHeading(AngleUnit.RADIANS));
    }

    public boolean isReady() {
        return localization.isReady();
    }

    public String status() {
        return String.valueOf(localization.getStatus());
    }
}
