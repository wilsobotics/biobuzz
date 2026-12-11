package org.firstinspires.ftc.teamcode;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class TeleOpDriver {

    public DcMotor frontLeftMotor;
    public DcMotor backLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor backRightMotor;

    public Follower follower;


    public TeleOpDriver(HardwareMap hardwareMap) {
        frontLeftMotor = hardwareMap.dcMotor.get("FrontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("BackLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("FrontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("BackRightMotor");
        follower = Constants.create(hardwareMap);

    }


    public void init(HardwareMap hardwareMap, DcMotor frontRightMotor,DcMotor backRightMotor) {


    }

    public void drive(Gamepad gamepad1, DcMotor frontLeftMotor, DcMotor frontRightMotor, DcMotor backLeftMotor, DcMotor backRightMotor, Follower follower) {


        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y*0.75,gamepad1.left_stick_x*0.75,gamepad1.right_stick_x*0.75);
        follower.update();

    }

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

    public void resetHeading(Follower follower) {
        follower.setHeading(0);
    }
}