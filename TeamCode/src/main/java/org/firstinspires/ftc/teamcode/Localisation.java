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
            return LocalisationConfig.UPPERHIVEX;
        } else {
            return LocalisationConfig.LOWERHIVEX;
        }
    }

    public double getCurrentActiveCellY(Follower follower) {
        if (follower.pose().y() > 70.75) {
            return LocalisationConfig.UPPERHIVEY;
        } else {
            return LocalisationConfig.LOWERHIVEY;
        }
    }

}
