package org.firstinspires.ftc.teamcode;

import static android.text.TextUtils.isEmpty;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;

public class  ManualTuner {
    Telemetry telemetry;
    HardwareMap hardwareMap;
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
        this.hardwareMap = hardwareMap;
        motors = this.hardwareMap.getAll(DcMotorEx.class);
        servos = this.hardwareMap.getAll(Servo.class);
        CRservos = this.hardwareMap.getAll(CRServo.class);

        components.add(Components.MOTOR);
        components.add(Components.SERVO);
        components.add(Components.CRSERVO);
        lowIndex = 0;

        this.telemetry = telemetry;

        reset_hardware();
    }

    public void reset_hardware() {
        for (int i = 0; i < servos.size(); i++) {
            servos.get(i).setPosition(0);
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

    public void loop(boolean scrollUpComponent, boolean scrollDownComponent, boolean scrollUpHardware, boolean scrollDownHardware, boolean increasePower, boolean decreasePower, boolean resetAllHardware, boolean turnOffActiveHardware) {
        if (scrollUpComponent) {
            lowIndex += 1;
        }
        if (scrollDownComponent) {
            lowIndex -= 1;
        }
        lowIndex = Math.floorMod(lowIndex, components.size());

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
        if (!motors.isEmpty()) {motorIndex = Math.floorMod(motorIndex, motors.size());}
        if (!servos.isEmpty()) {   servoIndex = Math.floorMod(servoIndex, servos.size());}
        if (!CRservos.isEmpty()) {   CRservoIndex = Math.floorMod(CRservoIndex, CRservos.size());}
        switch (components.get(lowIndex)) {
            case MOTOR:
                if (!motors.isEmpty()) {
                    DcMotorEx motor = motors.get(motorIndex);
                    if (increasePower) {
                        motor.setPower(motor.getPower() + 0.05);
                    }
                    if (decreasePower) {
                        motor.setPower(motor.getPower() - 0.05);
                    }
                    if (turnOffActiveHardware) {
                        motor.setPower(0);
                    }
                    telemetry.addData("current hardware (motor): ", hardwareMap.getNamesOf(motor));
                }
                break;

            case SERVO:
                if (!servos.isEmpty()) {
                    Servo servo = servos.get(servoIndex);
                    if (increasePower) {
                        PwmControl pwm = (PwmControl) servo;
                        pwm.setPwmEnable();
                        servo.setPosition(servo.getPosition() + 0.05);
                    }
                    if (decreasePower) {
                        PwmControl pwm = (PwmControl) servo;
                        pwm.setPwmEnable();
                        servo.setPosition(servo.getPosition() - 0.05);
                    }
                    if (turnOffActiveHardware) {
                        PwmControl pwmServo = (PwmControl) servo;
                        pwmServo.setPwmDisable();
                    }
                    telemetry.addData("current hardware (servo): ", hardwareMap.getNamesOf(servo));
                }
                break;
            case CRSERVO:
                if (!CRservos.isEmpty()) {
                    CRServo crservo = CRservos.get(CRservoIndex);
                    if (increasePower) {
                        crservo.setPower(crservo.getPower() + 0.05);
                    }
                    if (decreasePower) {
                        crservo.setPower(crservo.getPower() - 0.05);
                    }
                    if (turnOffActiveHardware) {
                        crservo.setPower(0);
                    }
                    telemetry.addData("current hardware (crservo): ", hardwareMap.getNamesOf(crservo));
                }
                break;
        }
        telemetry.addData("MOTORS", "");
        for (int i = 0; i < motors.size(); i++) {
            String name = hardwareMap.getNamesOf(motors.get(i)).toString();
            telemetry.addData(
                    name,
                    "power=%.2f position=%d velocity=%.1f current=%.2fA",
                    motors.get(i).getPower(),
                    motors.get(i).getCurrentPosition(),
                    motors.get(i).getVelocity(),
                    motors.get(i).getCurrent(CurrentUnit.AMPS)
            );
        }
        telemetry.addData("SERVOS", "");
        for (int i = 0; i < servos.size(); i++) {
            telemetry.addData(servos.get(i).getDeviceName(), servos.get(i).getPosition());
        }
        telemetry.addData("CRSERVOS", "");
        for (int i = 0; i < CRservos.size(); i++) {
            telemetry.addData(CRservos.get(i).getDeviceName(), CRservos.get(i).getPower());
        }
        if (resetAllHardware) {
            reset_hardware();
        }

    }
}
