package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Manual Tuner")
public class ManualTunerOpmode extends LinearOpMode {
    ManualTuner tuner;
    TeleOpDriver drive;

    @Override
    public void runOpMode() {
        drive  = new TeleOpDriver(hardwareMap, telemetry, gamepad1);
        tuner = new ManualTuner(hardwareMap, telemetry);
        waitForStart();
        while (opModeIsActive()) {
            drive.drive(1.0);
            tuner.loop(gamepad1.rightBumperWasPressed(), gamepad1.leftBumperWasPressed(), gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed(), gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed(), gamepad1.leftStickButtonWasPressed(), gamepad1.rightStickButtonWasPressed());
            telemetry.update();
        }
    }
}
