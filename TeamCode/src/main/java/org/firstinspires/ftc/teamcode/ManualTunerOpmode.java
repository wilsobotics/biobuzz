package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

@TeleOp(name = "Manual Tuner")
public class ManualTunerOpmode extends LinearOpMode {
    ManualTuner tuner = new ManualTuner(hardwareMap);
    TeleOpDriver drive  = new TeleOpDriver(hardwareMap, telemetry, gamepad1);

    @Override
    public void runOpMode() {
        waitForStart();
        while (opModeIsActive()) {
            drive.drive(0.75);
            tuner.periodic(gamepad1.touchpadWasPressed(), gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed(), gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed(), gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed());
            telemetry.addData("component", tuner.)
        }
    }
}
