package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import java.util.Currency;

public class Localisation {
    public double getlocationx(Follower follower) {
        Pose robotPose = follower.pose();
        return robotPose.x();
    }

    public double getlocationy(Follower follower) {
        Pose robotPose = follower.pose();
        return robotPose.y();
    }

    public double getHeading(Follower follower) {
        Pose robotPose = follower.pose();
        return Math.toRadians(robotPose.heading());
    }

    public double getVelocityx(Follower follower) {
        Velocity velocity = follower.velocity();
        return velocity.vx;
    }

    public double getVelocityy(Follower follower) {
        Velocity velocity = follower.velocity();
        return  velocity.vy;
    }

    public double getCurrentActiveCellX(Follower follower) {
        if (follower.pose().y() > 70.75) {
            return 58.9583333333333333333;
        } else {
            return 58.9583333333333333333;
        }
    }

    public double getCurrentActiveCellY(Follower follower) {
        if (follower.pose().y() > 70.75) {
            return 82.5416666666666666667;
        } else {
            return 58.9583333333333333333;
        }
    }

}
