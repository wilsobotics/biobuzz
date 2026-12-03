package org.firstinspires.ftc.teamcode;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    public enum State {
        DEFAULT,
        FLOWER,
        FAILSAFE,
        OFF,
    }
    State state = State.DEFAULT;
    public DcMotorEx flywheelMotor, flywheelMotor2;
    public CRServo turretServo, turretServo2, turretServo3;
    public DcMotorEx turretEncoder;
    public Servo hoodServo;
    private PIDf turretPIDf, flywheelPIDf;

    public double hood_angle_to_pos(double angle) {
        return ShooterConstants.HOOD_LOWER_POS + (angle - ShooterConstants.HOOD_LOWER_ANGLE) * ((ShooterConstants.HOOD_UPPER_POS - ShooterConstants.HOOD_LOWER_POS) / (ShooterConstants.HOOD_UPPER_ANGLE - ShooterConstants.HOOD_LOWER_ANGLE));
    }

    Sotm sotm = new Sotm();

    public void setTurretPower(Double power) {
        turretServo.setPower(power);
        turretServo2.setPower(power);
        turretServo3.setPower(power);
    }

    public void setFlywheelPower(Double power) {
        flywheelMotor.setPower(power);
        flywheelMotor2.setPower(power);
    }


    public Shooter(HardwareMap hardwareMap, Boolean turret_reset) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flywheelMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        turretServo = hardwareMap.get(CRServo.class, "turret1");
        turretServo2 = hardwareMap.get(CRServo.class, "turret2");
        turretServo3 = hardwareMap.get(CRServo.class, "turret3");
        turretEncoder = hardwareMap.get(DcMotorEx.class, "FrontLeft");
        hoodServo = hardwareMap.get(Servo.class, "hood");
        if (turret_reset) {turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);}


        flywheelMotor2.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public void initPeriodic() {
        turretPIDf = new PIDf();
        turretPIDf.reset();
        flywheelPIDf = new PIDf();
        flywheelPIDf.reset();
        state = State.DEFAULT;
    }

    public void periodic(Follower follower) {
        double globalTurretPos = turretEncoder.getCurrentPosition() + follower.pose().heading() * ShooterConstants.TURRET_RADIANS_TO_TICKS;
        double targetTurretPos;
        double targetFlywheelVelocity;
        double hoodAngle;
        if (state != State.OFF) {
            switch (state) {
                case FLOWER:
                    targetTurretPos = ShooterConstants.FLOWER_TURRET_POS;
                    targetFlywheelVelocity = ShooterConstants.FLOWER_FLYWHEEL_VELOCITY;
                    hoodAngle = ShooterConstants.FLOWER_HOOD_ANGLE;
                    break;
                case FAILSAFE:
                    targetTurretPos = ShooterConstants.FAILSAFE_TURRET_POS;
                    targetFlywheelVelocity = ShooterConstants.FAILSAFE_FLYWHEEL_VELOCITY;
                    hoodAngle = ShooterConstants.FAILSAFE_HOOD_ANGLE;
                    break;
                default:
                    targetTurretPos = Math.min(Math.max(sotm.yaw() * ShooterConstants.TURRET_RADIANS_TO_TICKS, -ShooterConstants.TURRET_WRAPAROUND), ShooterConstants.TURRET_WRAPAROUND);
                    targetFlywheelVelocity = sotm.velocity();
                    hoodAngle = sotm.hood_angle();
                    break;
            }
            flywheelPIDf.setConstants();
            hoodServo.setPosition(hood_angle_to_pos(hoodAngle));
            setFlywheelPower(flywheelPIDf.output(flywheelMotor.getVelocity(), targetFlywheelVelocity));
            setTurretPower(turretPIDf.output(globalTurretPos, targetTurretPos));
        } else {
            setFlywheelPower(0.0);
            setTurretPower(0.0);
        }
    }

}