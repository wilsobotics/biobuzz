package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Tip Detects", group = "Vision")
public class TipDetectsTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Instantiate the updated class with the active alliance
        TipDetects vision = new TipDetects(hardwareMap, "limelight", Alliance.RED);

        // Choose the alliance during init; the last bumper pressed wins.
        while (opModeInInit()) {
            if (gamepad1.left_bumper) {
                alliance = TipDetects.Alliance.RED;
            } else if (gamepad1.right_bumper) {
                alliance = TipDetects.Alliance.BLUE;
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
            telemetry.addData("Result Fresh", vision.isResultFresh());
            telemetry.addData("Result Age (ms)", vision.getResultAgeMs());

            telemetry.update();
        }

        vision.stop();
    }
}
