package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Tip Detects", group = "Vision")
public class TipDetectsTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Alliance alliance = Alliance.RED;

        // Choose the alliance during init; the last bumper pressed wins.
        while (opModeInInit()) {
            if (gamepad1.left_bumper) {
                alliance = Alliance.RED;
            } else if (gamepad1.right_bumper) {
                alliance = Alliance.BLUE;
            }

            telemetry.addLine("Left bumper = RED, right bumper = BLUE");
            telemetry.addData("Alliance", alliance);
            telemetry.addLine("Waiting for start...");
            telemetry.update();
        }

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        TipDetects vision = new TipDetects(hardwareMap, "limelight", alliance);

        while (opModeIsActive()) {
            vision.update();

            telemetry.addData("Alliance", alliance);
            telemetry.addData("Hive State", vision.getState());
            telemetry.addData("Seen Tags", vision.getDetectedClusterTags());
            telemetry.addData("Watchdog Time (s)", "%.2f", vision.getWatchdogTime());
            telemetry.addData("Camera Connected", vision.isCameraConnected());
            telemetry.update();
        }

        vision.stop();
    }
}
