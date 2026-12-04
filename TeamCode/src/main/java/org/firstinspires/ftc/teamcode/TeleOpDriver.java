package org.firstinspires.ftc.teamcode;


import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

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

        public DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        public DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        public DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        public DcMotor backRightMotor = hardwareMap.dcMotor.get("backRightMotor");

        public Follower follower = Constants.create(hardwareMap);;



    public void init(HardwareMap hardwareMap, DcMotor frontRightMotor,DcMotor backRightMotor) {

        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);



    }

    public void drive(Gamepad gamepad1, DcMotor frontLeftMotor, DcMotor frontRightMotor, DcMotor backLeftMotor, DcMotor backRightMotor, Follower follower) {

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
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
        return Math.toDegrees(robotPose.heading());
    }

    public void resetHeading(Follower follower) {
        follower.setHeading(0);
    }
}