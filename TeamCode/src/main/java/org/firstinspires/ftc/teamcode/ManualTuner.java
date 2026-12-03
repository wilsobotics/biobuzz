package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

public class ManualTuner {
    Telemetry telemetry;
    public enum Components {MOTOR, SERVO, CRSERVO}
    public ArrayList<Components> components = new ArrayList<>();
    public int lowIndex;
    public List<DcMotorEx> motors;
    public int motorIndex;
    public List<Servo> servos;
    public int servoIndex;
    public List<CRServo> CRservos;
    public int CRservoIndex;
    public ManualTuner(HardwareMap hardwareMap, Telemetry telemetry) {
        motors = hardwareMap.getAll(DcMotorEx.class);
        servos = hardwareMap.getAll(Servo.class);
        CRservos = hardwareMap.getAll(CRServo.class);

        components.add(Components.MOTOR);
        components.add(Components.SERVO);
        components.add(Components.CRSERVO);
        lowIndex = 0;

        this.telemetry = telemetry;
    }

    public void reset_hardware() {
        for (int i = 0; i < servos.size(); i++) {
            servos.get(i).setPosition(0.0);
            PwmControl pwm = (PwmControl) servos.get(i);
            pwm.setPwmDisable();
        }
        for (int i = 0; i < CRservos.size(); i++) {
            CRservos.get(i).setPower(0);
        }
        for (int i = 0; i < motors.size(); i++) {
            motors.get(i).setPower(0);
        }

    }

    public void periodic(boolean scrollUpComponent, boolean scrollDownComponent, boolean scrollUpHardware, boolean scrollDownHardware, boolean increasePower, boolean decreasePower, boolean changeState) {
        if (scrollUpComponent) {
            lowIndex += 1;
        }
        if (scrollDownComponent) {
            lowIndex -= 1;
        }
        lowIndex %= components.size();

        if (scrollUpHardware) {
            motorIndex += 1;
            servoIndex += 1;
            CRservoIndex += 1;
        }
        if (scrollDownHardware) {
            motorIndex -= 1;
            servoIndex -= 1;
            CRservoIndex -= 1;
        }
        motorIndex %= motors.size();
        servoIndex %= servos.size();
        CRservoIndex %= CRservos.size();
        switch (components.get(lowIndex)) {
            case MOTOR:
                DcMotor motor = motors.get(motorIndex);
                if (increasePower) {
                    motor.setPower(motor.getPower()+0.05);
                }
                if (decreasePower) {
                    motor.setPower(motor.getPower()-0.05);
                }
                telemetry.addData("current hardware (motor): ", motor.getDeviceName());

            case SERVO:
                Servo servo = servos.get(servoIndex);
                PwmControl pwm = (PwmControl) servo;
                pwm.setPwmEnable();
                if (increasePower) {
                    servo.setPosition(servo.getPosition()+0.05);
                }
                if (decreasePower) {
                    servo.setPosition(servo.getPosition()-0.05);
                }
                telemetry.addData("current hardware (servo): ", servo.getDeviceName());
            case CRSERVO:
                CRServo crservo = CRservos.get(CRservoIndex);
                if (increasePower) {
                    crservo.setPower(crservo.getPower()+0.05);
                }
                if (decreasePower) {
                    crservo.setPower(crservo.getPower()-0.05);
                }
                telemetry.addData("current hardware (crservo): ", crservo.getDeviceName());
        }
        telemetry.addData("MOTORS", "");
        for (int i = 0; i < motors.size(); i++) {
            telemetry.addData(motors.get(i).getDeviceName(), motors.get(i).getPower());
        }
        telemetry.addData("SERVOS", "");
        for (int i = 0; i < servos.size(); i++) {
            telemetry.addData(servos.get(i).getDeviceName(), servos.get(i).getPosition());
        }
        telemetry.addData("CRSERVOS", "");
        for (int i = 0; i < CRservos.size(); i++) {
            telemetry.addData(CRservos.get(i).getDeviceName(), CRservos.get(i).getPower());
        }

    }
}
