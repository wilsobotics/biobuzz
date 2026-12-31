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
        localiser.reset(0.0, 0.0, 0.0);
    }

    @Override
    public void loop() {
        Drivetrain.drive(gamepad1);
        shooter.periodic();
        intake.periodic();

        if (gamepad1.rightTriggerWasPressed()) {
            intake.shoot();
        } else if (gamepad1.rightBumperWasReleased()) {
            intake.intake();
        } else if (gamepad1.leftTriggerWasPressed()) {
            intake.reverse();
        } else {
            intake.stop();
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
