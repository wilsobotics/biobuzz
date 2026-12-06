package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.pedropathing.math.Pose;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Localization {
    TeleOpDriver Driver = new TeleOpDriver();
    public double getHeadingRadians() {
        double heading = Driver.getHeading(Driver.follower);
        return heading;
    }




    public Pose2D getPose() {
        Pose DaPose = Driver.follower.pose();
        double xConverter = DaPose.x();
        double yConverter = DaPose.y();
        double headingConv = DaPose.heading();
        return new Pose2D(DistanceUnit.INCH, xConverter,yConverter, AngleUnit.RADIANS,headingConv);
    }



}
