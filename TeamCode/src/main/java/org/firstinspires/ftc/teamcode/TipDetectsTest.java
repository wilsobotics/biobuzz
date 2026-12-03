package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Bench check for {@link TipDetects}: which set of HIVE AprilTags is visible, and therefore which
 * CELL is up this match. Left bumper = red, right bumper = blue.
 *
 * This is the diagnostic; the match OpModes read the same class if they need the hive state.
 */
@TeleOp(name = "Tip Detects", group = "Vision")
public class TipDetectsTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Choose the alliance during init; the last bumper pressed wins.
        Alliance alliance = Alliance.RED;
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

        TipDetects vision;
        try {
            vision = new TipDetects(hardwareMap, "limelight", alliance);
        } catch (RuntimeException e) {
            telemetry.addLine("Limelight unavailable: "
                    + e.getClass().getSimpleName() + ": " + e.getMessage());
            telemetry.update();
            while (opModeIsActive()) {
                idle();
            }
            return;
        }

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
