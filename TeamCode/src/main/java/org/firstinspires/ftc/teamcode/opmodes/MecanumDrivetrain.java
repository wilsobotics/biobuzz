package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Collections;
import java.util.Map;

/**
 * Pedro's {@link Drivetrain} over the four drive motors.
 *
 * The wheel mix is copied from {@code TeleOpDriver.applyWheelPowers} on purpose: +forward is toward
 * the front, +strafe is to the RIGHT and +turn is CLOCKWISE, and the two left motors are reversed
 * in hardware. If the two ever disagree, the auto drives in a mirror image of the TeleOp, so this
 * has to stay the single definition.
 *
 * Pedro asks for powers in [-1, 1] and handles its own path scaling; the normalisation here only
 * guarantees no wheel is asked for more than full power.
 */
public final class MecanumDrivetrain implements Drivetrain {
    private static final String FRONT_LEFT = "FrontLeftMotor";
    private static final String FRONT_RIGHT = "FrontRightMotor";
    private static final String BACK_LEFT = "BackLeftMotor";
    private static final String BACK_RIGHT = "BackRightMotor";

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final double[] wheels = new double[4];

    public MecanumDrivetrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void drive(DrivePowers powers, boolean brake) {
        mix(powers.forward(), powers.strafe(), powers.turn());
        double max = 1.0;
        for (double w : wheels) {
            max = Math.max(max, Math.abs(w));
        }
        frontLeft.setPower(wheels[0] / max);
        frontRight.setPower(wheels[1] / max);
        backLeft.setPower(wheels[2] / max);
        backRight.setPower(wheels[3] / max);
    }

    @Override
    public double maxScaling(DrivePowers a, DrivePowers b) {
        double max = 1.0;
        max = Math.max(max, maxOf(a));
        max = Math.max(max, maxOf(b));
        return max;
    }

    private double maxOf(DrivePowers p) {
        double f = p.forward();
        double s = p.strafe();
        double t = p.turn();
        double max = Math.abs(f + s + t);
        max = Math.max(max, Math.abs(f - s - t));
        max = Math.max(max, Math.abs(f - s + t));
        max = Math.max(max, Math.abs(f + s - t));
        return max;
    }

    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    @Override
    public void stop(boolean brake) {
        stop();
    }

    @Override
    public Map<String, Object> debug() {
        return Collections.emptyMap();
    }

    /** Linear interpolation between two motor power levels, for the follower's ramp maths. */
    @Override
    public double interpolateVelocity(double from, double to, double t) {
        return from + (to - from) * t;
    }

    private void mix(double forward, double strafe, double turn) {
        wheels[0] = forward + strafe + turn; // front left
        wheels[1] = forward - strafe - turn; // front right
        wheels[2] = forward - strafe + turn; // back left
        wheels[3] = forward + strafe - turn; // back right
    }
}
