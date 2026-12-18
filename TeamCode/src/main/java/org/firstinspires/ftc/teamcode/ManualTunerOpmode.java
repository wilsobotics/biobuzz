package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Manual Tuner")
public class ManualTunerOpmode extends LinearOpMode {
    ManualTuner tuner;
    TeleOpDriver drive;
    Localisation localiser;
    @Override
    public void runOpMode() {
        localiser = new Localisation(hardwareMap);
        drive = new TeleOpDriver(hardwareMap, localiser);
        tuner = new ManualTuner(hardwareMap, telemetry);
        waitForStart();
        while (opModeIsActive()) {
            drive.drive(gamepad1);
            telemetry.addData("yaw", localiser.getHeading());
            telemetry.addData("x", localiser.getPositionX());
            telemetry.addData("y", localiser.getPositionY());
            tuner.loop(
                    gamepad1.rightBumperWasPressed(),
                    gamepad1.leftBumperWasPressed(),
                    gamepad1.dpadRightWasPressed(),
                    gamepad1.dpadLeftWasPressed(),
                    gamepad1.dpadUpWasPressed(),
                    gamepad1.dpadDownWasPressed(),
                    gamepad1.leftStickButtonWasPressed(),
                    gamepad1.rightStickButtonWasPressed()
            );
            telemetry.update();
            localiser.update();
        }
    }
}
