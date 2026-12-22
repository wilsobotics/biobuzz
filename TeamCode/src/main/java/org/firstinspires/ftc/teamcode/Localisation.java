package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class Localisation {
    private Follower follower;

    public Localisation(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
        follower.setHeading(0);
    }
    public double getPositionX() {
        Pose robotPose = follower.pose();
        return robotPose.x();
    }

    public double getPositionY() {
        Pose robotPose = follower.pose();
        return robotPose.y();
    }

    public double getHeading() {
        Pose robotPose = follower.pose();
        return robotPose.heading();
    }

    public double getVelocityX() {
        Velocity velocity = follower.velocity();
        return velocity.vx;
    }

    public double getVelocityY() {
        Velocity velocity = follower.velocity();
        return  velocity.vy;
    }

    public double getCurrentActiveCellX() {
        if (follower.pose().y() > 70.75) {
            return LocalisationConfig.UPPER_CELL_X;
        } else {
            return LocalisationConfig.LOWER_CELL_X;
        }
    }

    public double getCurrentActiveCellY() {
        if (follower.pose().y() > 70.75) {
            return LocalisationConfig.UPPER_CELL_Y;
        } else {
            return LocalisationConfig.LOWER_CELL_Y;
        }
    }

    public double getCellZ() {
        return LocalisationConfig.CELL_Z;
    }

    public double getHeadingVelocity() {
        return follower.velocity().omega;
    }

    public void update() {
        follower.update();
    }

    public void reset(double x, double y, double heading) {
        follower.setPose(new Pose(x, y, heading));
    }

}
