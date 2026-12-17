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
    boolean ToIntakeOrNotToIntake = false;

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
        if(gamepad1.leftBumperWasPressed() || gamepad1.leftBumperWasReleased()) {
            ToIntakeOrNotToIntake = !ToIntakeOrNotToIntake;
        }
        if (ToIntakeOrNotToIntake) {
            intake.intake();
        }
        if(!ToIntakeOrNotToIntake) {
            intake.stop();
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
