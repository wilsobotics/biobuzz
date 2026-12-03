package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class IntakeTest extends OpMode {
    DcMotor motor;
    DcMotor motor2;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotor.class, "intake");
        motor2 = hardwareMap.get(DcMotor.class, "transfer");
    }

    @Override
    public void loop() {
        motor.setPower(gamepad1.right_trigger);
        motor2.setPower(gamepad1.right_trigger);
        telemetry.addData("Power", motor.getPower());
        telemetry.addData("Power 2", motor2.getPower());

    }
}
