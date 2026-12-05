package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
@TeleOp(name = "Tele-hopefully-Operational")
public class TeleOpController extends OpMode {
    TeleOpDriver Drivetrain = new TeleOpDriver();
    Intake intake = new Intake(hardwareMap);
    boolean TurretReset = false;
    Shooter shooter = new Shooter(hardwareMap,TurretReset);
    boolean ToIntakeOrNotToIntake = false;
    TeleConstant Constants = new TeleConstant();

    @Override
    public void init() {

        Drivetrain.init(hardwareMap, Drivetrain.frontRightMotor, Drivetrain.backRightMotor);
        shooter.initPeriodic();

    }

    @Override
    public void loop() {
        Drivetrain.drive(gamepad1,
                Drivetrain.frontLeftMotor,
                Drivetrain.frontRightMotor,
                Drivetrain.backLeftMotor,
                Drivetrain.backRightMotor, Drivetrain.follower);
        intake.periodic();
        shooter.periodic(Drivetrain.follower);
        if(gamepad1.leftBumperWasPressed()) {
            ToIntakeOrNotToIntake = !ToIntakeOrNotToIntake;
        }
        if(ToIntakeOrNotToIntake) {
            intake.intake();
        }
        if(!ToIntakeOrNotToIntake) {
            intake.stop();
        }
        if (gamepad1.triangleWasPressed()) {
            Drivetrain.resetHeading(Drivetrain.follower);
        }
        if(gamepad1.right_bumper) {
            intake.shoot();
            shooter.setFlywheelPower(TeleConstant.flywheelPower);

        }
        if(gamepad1.dpad_up) {
            shooter.setTurretPower(TeleConstant.TurretOn);
        }
        if(gamepad1.dpad_down) {
            shooter.setTurretPower(TeleConstant.TurretOff);
        }
        if(gamepad1.dpad_left) {
            shooter.state = Shooter.State.FLOWER;
        }
        if(gamepad1.dpad_right) {
            shooter.state = Shooter.State.FAILSAFE;
        }


    }
}
