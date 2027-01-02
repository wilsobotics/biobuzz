package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    Localisation localiser;
    // DEFAULT: auto turret aiming, auto flywheel velocity adjustment, auto hood adjustment (desired state for matches)
    // FLOWER: static turret, flywheel, hood, set to values where shooting from a specific position allows for flower scoring
    // FAILSAFE: static turret, hood, flywheel, all can be manually adjusted.
    // OFF: everything powered off
    public enum State {
        DEFAULT,
        FLOWER,
        FAILSAFE,
        OFF,
    }
    State state;
    public DcMotorEx flywheelMotor, flywheelMotor2;
    public CRServo turretServo, turretServo2, turretServo3;
    public DcMotorEx turretEncoder;
    public Servo hoodServo;
    private PIDf turretPIDf, flywheelPIDf, turretMinorPIDf;
    public double turretZeroPos;
    public double targetTurretPos;
    public double targetFlywheelVelocity;
    public double hoodAngle;
    public Sotm sotm = new Sotm();
    public InterplutSotm interplutSotm = new InterplutSotm();
    public Pwm turretPwm;

    // converts a hood angle in radians to output servo position
    // clamped for max/min servo positions to stop movement beyond physical limits

    public Shooter(HardwareMap hardwareMap, Localisation localiser, boolean reset) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flywheelMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        turretServo = hardwareMap.get(CRServo.class, "turret1");
        turretServo2 = hardwareMap.get(CRServo.class, "turret2");
        turretServo3 = hardwareMap.get(CRServo.class, "turret3");
        turretEncoder = hardwareMap.get(DcMotorEx.class, "FrontLeftMotor");
        hoodServo = hardwareMap.get(Servo.class, "hood");
        flywheelMotor2.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        this.localiser = localiser;
        turretPIDf = new PIDf(
                hardwareMap,
                ShooterConstants.TURRET_KP,
                ShooterConstants.TURRET_KI,
                ShooterConstants.TURRET_KD,
                ShooterConstants.TURRET_KS,
                ShooterConstants.TURRET_KV,
                false,
                ShooterConstants.TURRET_PID_LOOP_TIME,
                ShooterConstants.TURRET_KS_DEADBAND,
                ShooterConstants.TURRET_MAX_I
        );
        turretMinorPIDf = new PIDf(
                hardwareMap,
                ShooterConstants.TURRET_MINOR_KP,
                ShooterConstants.TURRET_MINOR_KI,
                ShooterConstants.TURRET_MINOR_KD,
                ShooterConstants.TURRET_MINOR_KS,
                ShooterConstants.TURRET_MINOR_KV,
                false,
                ShooterConstants.TURRET_MINOR_PID_LOOP_TIME,
                ShooterConstants.TURRET_MINOR_KS_DEADBAND,
                ShooterConstants.TURRET_MINOR_MAX_I
        );
        flywheelPIDf = new PIDf(
                hardwareMap,
                ShooterConstants.FLYWHEEL_KP,
                ShooterConstants.FLYWHEEL_KI,
                ShooterConstants.FLYWHEEL_KD,
                ShooterConstants.FLYWHEEL_KS,
                ShooterConstants.FLYWHEEL_KV,
                true,
                ShooterConstants.FLYWHEEL_PID_LOOP_TIME,
                ShooterConstants.FLYWHEEL_KS_DEADBAND,
                ShooterConstants.FLYWHEEL_MAX_I
        );
        turretPwm = new Pwm(ShooterConstants.TURRET_PWM_PERIOD, ShooterConstants.TURRET_PWM_BASE_POWER, ShooterConstants.TURRET_PWM_POWER_DEADBAND);

        state = State.DEFAULT;

        if (reset) {turretZeroPos = turretEncoder.getCurrentPosition();} else {turretZeroPos=0;}
    }

    private double hood_angle_to_pos(double angle) {
        double angleRange = ShooterConstants.HOOD_UPPER_ANGLE - ShooterConstants.HOOD_LOWER_ANGLE;
        // when the lower_angle = upper_angle, set pos to lower limit (avoids division by zero)
        if (Math.abs(angleRange) < 1e-9) {
            return ShooterConstants.HOOD_LOWER_POS;
        }
        return Math.max(ShooterConstants.HOOD_UPPER_POS, Math.min(ShooterConstants.HOOD_LOWER_POS, ShooterConstants.HOOD_LOWER_POS + (angle - ShooterConstants.HOOD_LOWER_ANGLE) * ((ShooterConstants.HOOD_UPPER_POS - ShooterConstants.HOOD_LOWER_POS) / (ShooterConstants.HOOD_UPPER_ANGLE - ShooterConstants.HOOD_LOWER_ANGLE))));
    }

    // converts a global target turret angle in radians to a local turret pos
    // applies the robot heading offset to calculate the local angle (relative to the bot not the field)
    private double global_turret_angle_to_local_ticks(double angle) {
        double local_angle = (angle - localiser.getHeading())%(2*Math.PI);
        if (local_angle > Math.PI) {
            local_angle -= 2*Math.PI;
        } else if (local_angle < -Math.PI) { local_angle += 2 * Math.PI; }
        return local_angle*ShooterConstants.TURRET_TICKS_PER_RADIAN;
    }

    // limits turret movement past physical limits
    private double clamp_turret_ticks(double ticks) {
        return Math.min(Math.max(ticks, ShooterConstants.TURRET_MIN_TICKS), ShooterConstants.TURRET_MAX_TICKS);
    }

    // returns current turret position applying the beginning offset
    private double turret_current_ticks() {
        return -turretZeroPos + turretEncoder.getCurrentPosition();
    }

    // applies the same power to all three continuous servos controlling the turret
    private void setTurretPower(double power) {
        if (power > 0) {
            power += ShooterConstants.TURRET_OFFSET_POSITIVE;
            power = Math.max(0, power);
        } else if (power < 0) {
            power -= ShooterConstants.TURRET_OFFSET_NEGATIVE;
            power = Math.min(0, power);
        }
        turretServo.setPower(power);
        turretServo2.setPower(power);
        turretServo3.setPower(power);
    }

    // applies the same power to both motors controlling the flywheel
    private void setFlywheelPower(double power) {
        flywheelMotor.setPower(power);
        flywheelMotor2.setPower(power);
    }

    public double velocityToTicks(double velocity, double theta) {
        return ShooterConstants.RPM_V *velocity + ShooterConstants.RPM_THETA*theta + ShooterConstants.RPM_C;
    }


    // returns a boolean that determines if a ball shot is likely to score
    // calculates the straight line distance from the bot to the cell
    public boolean readyToShoot() {
        double rx = localiser.getPositionX();
        double ry = localiser.getPositionY();
        double gx = localiser.getCurrentActiveCellX();
        double gy = localiser.getCurrentActiveCellY();
        double dx = gx - rx;
        double dy = gy - ry;
        double distanceToCell = Math.hypot(dx, dy);
        double angleToCell;
        if (ry < 70.75) {
            angleToCell = Math.atan2(dy, dx) - Math.PI / 2;
        } else {
            angleToCell = Math.atan2(-dy, dx) - Math.PI / 2;
        }

        return Math.abs(targetFlywheelVelocity - flywheelMotor.getVelocity()) < ShooterConstants.FLYWHEEL_ERROR_THRESHOLD &&
                Math.abs(targetTurretPos - turret_current_ticks()) < ShooterConstants.TURRET_ERROR_THRESHOLD &&
                Math.abs(distanceToCell) < ShooterConstants.MAX_DISTANCE_TO_SHOOT &&
                Math.abs(angleToCell) < ShooterConstants.MAX_ANGLE_TO_SHOOT;

    }

    public void periodic() {
        if (state != State.OFF) {
//            sotm.update(
//                    localiser.getPositionX(),
//                    localiser.getPositionY(),
//                    ShooterConstants.SHOOTER_Z,
//                    localiser.getCurrentActiveCellX(),
//                    localiser.getCurrentActiveCellY(),
//                    localiser.getCellZ(),
//                    localiser.getVelocityX(),
//                    localiser.getVelocityY(),
//                    0 // robot is not levitating
//
//            );

            interplutSotm.update(
                    localiser.getPositionX(),
                    localiser.getPositionY(),
                    ShooterConstants.SHOOTER_Z,
                    localiser.getCurrentActiveCellX(),
                    localiser.getCurrentActiveCellY(),
                    localiser.getCellZ(),
                    localiser.getVelocityX(),
                    localiser.getVelocityY(),
                    0,
                    flywheelMotor.getVelocity()
            );

            flywheelPIDf.setConstants(ShooterConstants.FLYWHEEL_KP,
                    ShooterConstants.FLYWHEEL_KI,
                    ShooterConstants.FLYWHEEL_KD,
                    ShooterConstants.FLYWHEEL_KS,
                    ShooterConstants.FLYWHEEL_KV,
                    ShooterConstants.FLYWHEEL_PID_LOOP_TIME,
                    ShooterConstants.FLYWHEEL_KS_DEADBAND,
                    ShooterConstants.FLYWHEEL_MAX_I
            );
            turretPIDf.setConstants(
                    ShooterConstants.TURRET_KP,
                    ShooterConstants.TURRET_KI,
                    ShooterConstants.TURRET_KD,
                    ShooterConstants.TURRET_KS,
                    ShooterConstants.TURRET_KV,
                    ShooterConstants.TURRET_PID_LOOP_TIME,
                    ShooterConstants.TURRET_KS_DEADBAND,
                    ShooterConstants.TURRET_MAX_I
            );
            turretMinorPIDf.setConstants(
                    ShooterConstants.TURRET_MINOR_KP,
                    ShooterConstants.TURRET_MINOR_KI,
                    ShooterConstants.TURRET_MINOR_KD,
                    ShooterConstants.TURRET_MINOR_KS,
                    ShooterConstants.TURRET_MINOR_KV,
                    ShooterConstants.TURRET_MINOR_PID_LOOP_TIME,
                    ShooterConstants.TURRET_MINOR_KS_DEADBAND,
                    ShooterConstants.TURRET_MINOR_MAX_I
            );
            turretPwm.config(ShooterConstants.TURRET_PWM_PERIOD, ShooterConstants.TURRET_PWM_BASE_POWER, ShooterConstants.TURRET_PWM_POWER_DEADBAND);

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
                    targetTurretPos = clamp_turret_ticks(global_turret_angle_to_local_ticks(interplutSotm.yaw()));
                    targetFlywheelVelocity = interplutSotm.velocity();
                    hoodAngle = interplutSotm.pitch();
                    break;
            }
            hoodServo.setPosition(hoodAngle);
            setFlywheelPower(flywheelPIDf.output(flywheelMotor.getVelocity(), targetFlywheelVelocity, targetFlywheelVelocity));

            double turretPIDfOutput;
            if (Math.abs(targetTurretPos - turret_current_ticks()) > ShooterConstants.TURRET_MINOR_PIDF_THRESHOLD) {
                turretPIDfOutput = turretPIDf.output(turret_current_ticks(), targetTurretPos, localiser.getHeadingVelocity());
            } else {
                turretPIDfOutput = turretMinorPIDf.output(turret_current_ticks(), targetTurretPos, localiser.getHeadingVelocity());
            }
            setTurretPower(turretPwm.update(turretPIDfOutput));
        } else {
            setFlywheelPower(0.0);
            setTurretPower(0.0);
        }
    }

}
