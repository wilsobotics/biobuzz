package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Tele-hopefully-Operational")
public class TeleOpController extends OpMode {
    TeleOpDriver Drivetrain;
    Intake intake;
    boolean turretReset = false;
    Localisation localiser;
    Shooter shooter;
    boolean reverseIntake;
    boolean toIntakeOrNotToIntake = false;
    boolean shoot;

    @Override
    public void init() {
        Drivetrain = new TeleOpDriver(hardwareMap, localiser);
        intake = new Intake(hardwareMap);
        localiser = new Localisation(hardwareMap);
        shooter = new Shooter(hardwareMap, localiser, turretReset);
    }

    @Override
    public void loop() {
        Drivetrain.drive(gamepad1,
                Drivetrain.frontLeftMotor,
                Drivetrain.frontRightMotor,
                Drivetrain.backLeftMotor,
                Drivetrain.backRightMotor
        );
        intake.periodic();
        shooter.periodic();

        toIntakeOrNotToIntake = gamepad1.right_trigger > 0.4;
        reverseIntake = gamepad1.left_trigger > 0.4;
        shoot = gamepad1.right_bumper;
        if (shoot) {
            intake.shoot();
        } else if (reverseIntake) {
            intake.reverse();
        } else if (toIntakeOrNotToIntake) {
            intake.intake();
        } else {
            intake.stop();
        }

        if (gamepad1.leftBumperWasPressed()) {
            intake.pivotFlowerIntake();
        }

        if (gamepad1.triangleWasPressed()) {
            localiser.reset(70.5, 70.5, 0);
        }

        if(gamepad1.dpad_left) {
            shooter.state = Shooter.State.FLOWER;
        }
        if(gamepad1.dpad_right) {
            shooter.state = Shooter.State.FAILSAFE;
        }


    }
}
