package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Tele-hopefully-Operational")
public class TeleOpController extends OpMode {
    TeleOpDriver Drivetrain;
    Intake intake;
    boolean turretReset = true;
    Localisation localiser;
    Shooter shooter;
    boolean reverseIntake;
    boolean toIntakeOrNotToIntake = false;
    boolean shoot;
    DashboardTelemetry dashboard;

    @Override
    public void init() {
        localiser = new Localisation(hardwareMap);
        Drivetrain = new TeleOpDriver(hardwareMap, localiser);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, localiser, turretReset);
        dashboard = new DashboardTelemetry(shooter);
        localiser.reset(72.0, 8.0, 0.0);
    }

    @Override
    public void loop() {
        Drivetrain.drive(gamepad1);
        shooter.periodic();

        if (gamepad1.right_bumper) {
            intake.lowerRoller.setPower(IntakeConfig.intakePower);
            intake.upperRoller.setPower(-IntakeConfig.intakePower);
            intake.door.setPosition(IntakeConfig.doorOpen);
        } else if (gamepad1.right_trigger > 0.4) {
            intake.lowerRoller.setPower(IntakeConfig.intakePower);
            intake.upperRoller.setPower(-IntakeConfig.intakePower);
            intake.door.setPosition(IntakeConfig.doorClosed);
        } else if (gamepad1.left_trigger > 0.4) {
            intake.lowerRoller.setPower(-IntakeConfig.intakePower);
            intake.upperRoller.setPower(IntakeConfig.intakePower);
            intake.door.setPosition(IntakeConfig.doorClosed);
        } else {
            intake.lowerRoller.setPower(0);
            intake.upperRoller.setPower(0);
            intake.door.setPosition(IntakeConfig.doorClosed);
        }

        if (gamepad1.leftBumperWasPressed()) {
            intake.pivotFlowerIntake();
        }

        if (gamepad1.triangleWasPressed()) {
            localiser.reset(70.5, 70.5, 0);
        }

        if(gamepad1.dpadLeftWasPressed()) {
            shooter.state = Shooter.State.FLOWER;
        }
        if(gamepad1.dpadRightWasPressed()) {
            shooter.state = Shooter.State.FAILSAFE;
        }
        if(gamepad1.dpadUpWasPressed()) {
            shooter.state = Shooter.State.OFF;
        }
        if(gamepad1.squareWasPressed()) {
            shooter.state = Shooter.State.DEFAULT;
        }
        localiser.update();
        dashboard.update();


    }
}
