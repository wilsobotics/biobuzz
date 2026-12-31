package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// intake() / reverse() / shoot() / stop(): choose what the rollers should do. Once is enough, every loop is fine too.
// SHOOT holds the roller speeds with PIDf (togglePidf() switches it to plain power). Every other state is plain power.
// periodic(): MUST be called every loop. Counts balls and runs the PIDf while shooting.
// pivotFlowerIntake(): toggles the flower intake up/down, separate from the rollers.
// Settings live in IntakeConfig. If a motor or the door is missing, the commands do nothing (see getFault()).
public class Intake {
    // FULL and EJECT happen by themselves in periodic()
    public enum IntakeState { OFF, INTAKE, FULL, REVERSE, EJECT, SHOOT }

    public final DcMotorEx lowerRoller, upperRoller;
    public final Servo door;
    public final Servo pivot;                  // optional
    private final DigitalChannel beamBreak;    // optional: no beam break = no ball counting
    private final String fault;                // empty when healthy

    private PIDf lowerPidf, upperPidf;         // one each: a ball can slow one roller and not the other

    private boolean usePidf = true;            // false = SHOOT uses plain power

    private IntakeState state = IntakeState.OFF;
    private int ballCount = 0;
    private boolean ballWasInBeam = false;
    private final ElapsedTime countTimer = new ElapsedTime();
    private final ElapsedTime ejectTimer = new ElapsedTime();

    public Intake(HardwareMap hw) {
        // tryGet gives null instead of crashing when a name isn't in the robot configuration
        lowerRoller = hw.tryGet(DcMotorEx.class, "lowerIntake");
        upperRoller = hw.tryGet(DcMotorEx.class, "upperIntake");
        door = hw.tryGet(Servo.class, "door");
        pivot = hw.tryGet(Servo.class, "flower");
        beamBreak = hw.tryGet(DigitalChannel.class, "beamBreak");

        fault = (lowerRoller == null ? "lowerIntake not found. " : "")
                + (upperRoller == null ? "upperIntake not found. " : "")
                + (door == null ? "door not found. " : "");

        if (beamBreak != null) beamBreak.setMode(DigitalChannel.Mode.INPUT);
        if (!isAvailable()) return;

        lowerPidf = new PIDf(hw, IntakeConfig.lowerKP, IntakeConfig.lowerKI, IntakeConfig.lowerKD, IntakeConfig.lowerKS, IntakeConfig.lowerKV,
                true, IntakeConfig.pidLoopTime, IntakeConfig.kSDeadband, IntakeConfig.maxI);
        upperPidf = new PIDf(hw, IntakeConfig.upperKP, IntakeConfig.upperKI, IntakeConfig.upperKD, IntakeConfig.upperKS, IntakeConfig.upperKV,
                true, IntakeConfig.pidLoopTime, IntakeConfig.kSDeadband, IntakeConfig.maxI);
        lowerRoller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // the hub's own speed control stays off
        upperRoller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lowerRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        upperRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lowerRoller.setDirection(IntakeConfig.lowerReversed ? Direction.REVERSE : Direction.FORWARD);
        upperRoller.setDirection(IntakeConfig.upperReversed ? Direction.REVERSE : Direction.FORWARD);
        door.setPosition(IntakeConfig.doorClosed);
    }

    // ---- commands: calling once is enough, every loop is fine too ----
    public void intake() {
        if (state == IntakeState.FULL || state == IntakeState.EJECT) return;   // already intaking, don't interrupt
        setState(IntakeState.INTAKE);
    }
    public void reverse() { setState(IntakeState.REVERSE); }
    public void shoot()   { setState(IntakeState.SHOOT); }
    public void stop()    { setState(IntakeState.OFF); }

    // Switches SHOOT between PIDf and plain power.
    public void togglePidf() { usePidf = !usePidf; }

    public void pivotFlowerIntake() {
        if (pivot == null) return;
        pivot.setPosition(pivot.getPosition() == IntakeConfig.pivotUp ? IntakeConfig.pivotDown : IntakeConfig.pivotUp);
    }

    // Sets the rollers and door once for the new state.
    public void setState(IntakeState s) {
        if (!isAvailable()) return;
        if (s == IntakeState.SHOOT) ballCount = 0;                          // shooting empties the intake
        if (s == IntakeState.INTAKE && isFull()) s = IntakeState.FULL;      // no room: just hold
        if (s == IntakeState.SHOOT && state != IntakeState.SHOOT) {         // new shot: forget old errors
            lowerPidf.reset();
            upperPidf.reset();
        }
        state = s;
        switch (s) {
            case INTAKE:  setRollers(IntakeConfig.lowerIntakePower, IntakeConfig.upperIntakePower); break;
            case FULL:    setRollers(IntakeConfig.lowerFullPower, IntakeConfig.upperFullPower); break;
            case REVERSE: setRollers(IntakeConfig.lowerReversePower, IntakeConfig.upperReversePower); break;
            case EJECT:   setRollers(IntakeConfig.ejectPower, IntakeConfig.upperFullPower); break; // only lower spits out
            case SHOOT:   break;   // periodic() runs the rollers
            default:      setRollers(0, 0);
        }
        door.setPosition(s == IntakeState.SHOOT ? IntakeConfig.doorOpen : IntakeConfig.doorClosed);
    }

    // Plain power. Positive = balls go in. The rollers face each other, so the upper one spins the opposite way.
    private void setRollers(double lower, double upper) {
        lowerRoller.setPower(lower);
        upperRoller.setPower(-upper);
    }

    // ---- PIDf (SHOOT only) ----
    // Loads the latest numbers, so dashboard changes work straight away. Each roller has its own.
    private void updateConstants() {
        lowerPidf.setConstants(IntakeConfig.lowerKP, IntakeConfig.lowerKI, IntakeConfig.lowerKD, IntakeConfig.lowerKS, IntakeConfig.lowerKV,
                IntakeConfig.pidLoopTime, IntakeConfig.kSDeadband, IntakeConfig.maxI);
        upperPidf.setConstants(IntakeConfig.upperKP, IntakeConfig.upperKI, IntakeConfig.upperKD, IntakeConfig.upperKS, IntakeConfig.upperKV,
                IntakeConfig.pidLoopTime, IntakeConfig.kSDeadband, IntakeConfig.maxI);
    }

    // Reads each roller's speed and gives it the power it needs to reach its target.
    private void runShootPidf() {
        updateConstants();
        double lowerTarget = IntakeConfig.lowerShootPower * IntakeConfig.lowerMaxVelocity;    // ticks/s
        double upperTarget = -IntakeConfig.upperShootPower * IntakeConfig.upperMaxVelocity;
        lowerRoller.setPower(lowerPidf.output(lowerRoller.getVelocity(), lowerTarget, lowerTarget));
        upperRoller.setPower(upperPidf.output(upperRoller.getVelocity(), upperTarget, upperTarget));
    }

    // ---- call every loop ----
    public void periodic() {
        if (!isAvailable()) return;

        boolean inBeam = isBeamBroken();
        boolean arrived = inBeam && !ballWasInBeam && countTimer.seconds() > IntakeConfig.countCooldownSeconds;
        ballWasInBeam = inBeam;
        if (arrived) countTimer.reset();

        switch (state) {
            case INTAKE:
                if (arrived) ballCount++;
                if (isFull()) setState(IntakeState.FULL);
                break;
            case FULL:
                if (!isFull()) setState(IntakeState.INTAKE);
                else if (arrived) { ejectTimer.reset(); setState(IntakeState.EJECT); }
                break;
            case EJECT:
                if (ejectTimer.seconds() > IntakeConfig.ejectTimeSeconds) setState(IntakeState.FULL);
                break;
            default:   // OFF, REVERSE, SHOOT: nothing automatic
        }

        if (state == IntakeState.SHOOT) {
            if (usePidf) runShootPidf();
            else setRollers(IntakeConfig.lowerShootPower, IntakeConfig.upperShootPower);
        }
    }

    public boolean isBeamBroken() {
        return beamBreak != null && beamBreak.getState() != IntakeConfig.beamActiveLow;
    }

    // ---- getters ----
    public IntakeState getState()  { return state; }
    public boolean isPidfOn()      { return usePidf; }
    public int getBallCount()      { return ballCount; }
    public void resetBallCount()   { ballCount = 0; }
    public boolean isFull()        { return ballCount >= IntakeConfig.maxBalls; }
    public boolean hasBeamBreak()  { return beamBreak != null; }
    public boolean isAvailable()   { return fault.isEmpty(); }
    public String getFault()       { return fault; }
}
