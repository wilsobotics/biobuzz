package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
@TeleOp(name = "Tele-hopefully-Operational")
public class TeleOpController extends OpMode {
    TeleOpDriver Drivetrain;
    Intake intake;
    boolean TurretReset = false;
    Compatability local;
    Sotm sotm;
    Shooter shooter;
    boolean ToIntakeOrNotToIntake = false;
    TeleConstant Constants = new TeleConstant();

    @Override
    public void init() {
        Drivetrain = new TeleOpDriver(hardwareMap);
        intake = new Intake(hardwareMap);
        local = new Compatability();
        sotm = new Sotm();
        shooter = new Shooter(hardwareMap,local,sotm,TurretReset);

        Drivetrain.init(hardwareMap, Drivetrain.frontRightMotor, Drivetrain.backRightMotor);


    }

    @Override
    public void loop() {
        Drivetrain.drive(gamepad1,
                Drivetrain.frontLeftMotor,
                Drivetrain.frontRightMotor,
                Drivetrain.backLeftMotor,
                Drivetrain.backRightMotor, Drivetrain.follower);
        intake.periodic();
        shooter.periodic();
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

        if(gamepad1.dpad_left) {
            shooter.state = Shooter.State.FLOWER;
        }
        if(gamepad1.dpad_right) {
            shooter.state = Shooter.State.FAILSAFE;
        }


    }
}
