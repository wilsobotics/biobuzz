package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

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

    List<LynxModule> allHubs;

    @Override
    public void init() {
        localiser = new Localisation(hardwareMap);
        Drivetrain = new TeleOpDriver(hardwareMap, localiser);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, localiser, turretReset);
        dashboard = new DashboardTelemetry(shooter, intake);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        localiser.reset(0.0, 0.0, 0.0);
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        Drivetrain.drive(gamepad1);
        shooter.periodic();
        intake.periodic();

        if (gamepad1.right_bumper) {
            intake.shoot();
        } else if (gamepad1.right_trigger > 0.4) {
            intake.intake();
        } else if (gamepad1.left_trigger > 0.4) {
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
