package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.HashMap;
import java.util.List;

public class ManualTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        int i = 0;
        String activeHardwareType = "DcMotorEx";

        while (opModeIsActive()) {

        }
    }

    public void initHardware(HardwareMap hardwareMap) {
        List<DcMotorEx> motors = hardwareMap.getAll(DcMotorEx.class);
        HashMap<DcMotorEx, Double> motors_tune = new HashMap<>();
        for (int i = 0; i < motors.size(); i++) { motors_tune.put(motors.get(i), 0.0); }

        List<Servo> servos = hardwareMap.getAll(Servo.class);
        HashMap<Servo, Double> servos_tune = new HashMap<>();
        for (int i = 0; i < servos.size(); i++) { servos_tune.put(servos.get(i), 0.0); }

        List<CRServo> CRservos = hardwareMap.getAll(CRServo.class);
        HashMap<CRServo, Double> CRservos_tune = new HashMap<>();
        for (int i = 0; i < CRservos.size(); i++) { CRservos_tune.put(CRservos.get(i), 0.0); }
    }
}
