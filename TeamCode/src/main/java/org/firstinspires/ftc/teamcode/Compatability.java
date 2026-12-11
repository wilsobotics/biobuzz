package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
@Disabled
public class Compatability extends LinearOpMode {
    TeleOpDriver Driver = new TeleOpDriver(hardwareMap);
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


    @Override
    public void runOpMode() throws InterruptedException {

    }
}
