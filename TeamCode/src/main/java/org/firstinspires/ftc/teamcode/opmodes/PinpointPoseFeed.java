package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.perception.Angles;

/**
 * The robot pose read straight from the Pinpoint through the FTC SDK, in the Pedro frame. Stands in
 * for the Pedro follower in our test OpModes that do not drive (push the robot by hand), so they do
 * not depend on the drivetrain team's classes. Pod settings are in {@link PerceptionTestConfig}.
 */
public final class PinpointPoseFeed {
    private final GoBildaPinpointDriver odo;
    private Pose start = new Pose(0, 0, 0);
    private Pose last = start;

    public PinpointPoseFeed(HardwareMap hw) {
        odo = hw.get(GoBildaPinpointDriver.class, PerceptionTestConfig.PINPOINT_NAME);
        odo.setOffsets(PerceptionTestConfig.POD_OFFSET_X_MM, PerceptionTestConfig.POD_OFFSET_Y_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                PerceptionTestConfig.X_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                PerceptionTestConfig.Y_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }

    /**
     * Zeroes the Pinpoint and anchors it at a Pedro pose. The Pinpoint's own frame matches Pedro's
     * (+x forward, +y left, heading CCW), so its readings are rotated and added to this start pose.
     */
    public void start(Pose pedroStart) {
        start = pedroStart;
        last = pedroStart;
        odo.resetPosAndIMU();
    }

    /** Reads the Pinpoint (one bus read) and returns the pose in the Pedro frame. */
    public Pose update() {
        odo.update();
        Pose2D p = odo.getPosition();
        double rx = p.getX(DistanceUnit.INCH);
        double ry = p.getY(DistanceUnit.INCH);
        double h = start.heading();
        double c = Math.cos(h);
        double s = Math.sin(h);
        last = new Pose(start.x() + c * rx - s * ry, start.y() + s * rx + c * ry,
                Angles.wrap(h + p.getHeading(AngleUnit.RADIANS)));
        return last;
    }

    /** Last pose read, Pedro frame. */
    public Pose pose() {
        return last;
    }

    public boolean isReady() {
        return odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public String status() {
        return String.valueOf(odo.getDeviceStatus());
    }
}
