package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.collect.Alliance;
import org.firstinspires.ftc.teamcode.collect.PathFollower;

import java.util.ArrayList;
import java.util.List;

/**
 * The auto, as a plain state machine (no hardware, so it is unit-tested): the hardcoded
 * {@link AutoRoute} legs, then the tip game (Weaver collect -> drive to the shot spot -> shoot,
 * repeated) while time is left, then park. A time guard drops whatever is running and parks
 * {@link AutoConfig#PARK_RESERVE_SEC} before the end. No shoot-on-the-move: every shot is taken
 * standing still. Call {@link #update} every loop after follower.update().
 */
public final class AutoSequencer {
    public enum Phase { IDLE, DRIVE, SPINUP, FEED, HOLD_INTAKE, COLLECT, PARK, DONE }

    private final List<AutoLeg> legs;
    private final AutoLeg park;
    private final AutoLeg tipShot;
    private final Pose goal;
    private final PathFollower drive;
    private final AutoParts.Shooter shooter;
    private final AutoParts.Intake intake;
    private final AutoParts.CollectorFactory collectors;

    /** Closer than this to a leg's end counts as there already. */
    static final double ALREADY_THERE_IN = 1.0;

    private Phase phase = Phase.IDLE;
    private int next;                       // index of the next route leg
    private AutoLeg leg;                    // leg being driven / acted on
    private boolean intakeAfterShot;
    private AutoParts.Collector collector;
    private long startMs, phaseMs;
    private int emptyRounds;
    private int shots;
    private final ArrayList<String> log = new ArrayList<String>();

    public AutoSequencer(Alliance alliance, Pose goal, PathFollower drive, AutoParts.Shooter shooter,
                         AutoParts.Intake intake, AutoParts.CollectorFactory collectors) {
        this.legs = AutoRoute.legs(alliance);
        this.park = AutoRoute.park(alliance);
        this.tipShot = AutoRoute.tipShot(alliance);
        this.goal = goal;
        this.drive = drive;
        this.shooter = shooter;
        this.intake = intake;
        this.collectors = collectors;
    }

    public void start(long nowMs) {
        startMs = nowMs;
        next = 0;
        nextStep(nowMs);
    }

    public void update(long nowMs) {
        if (phase == Phase.IDLE || phase == Phase.DONE) {
            return;
        }
        if (phase != Phase.PARK && remainingSec(nowMs) <= AutoConfig.PARK_RESERVE_SEC) {
            note(nowMs, "time: park");
            abortCurrent();
            startPark(nowMs);
        }
        boolean shooting = phase == Phase.SPINUP || phase == Phase.FEED;
        if (shooting) {
            shooter.aim(ShotSolver.solve(drive.pose(), goal));
        } else {
            shooter.idle();
        }
        long inPhase = nowMs - phaseMs;
        switch (phase) {
            case DRIVE:
                if (!drive.isBusy()) {
                    arrived(nowMs);
                }
                break;
            case SPINUP: {
                boolean ready = shooter.ready();
                boolean timedOut = inPhase >= AutoConfig.SPINUP_TIMEOUT_MS;
                if (!ready && !timedOut) {
                    break;
                }
                // The timeout exists for a lagging reading, not for a wheel that never turned:
                // feeding a dead flywheel throws the hopper on the floor.
                double velocity = Math.abs(shooter.flywheelVelocity());
                if (!ready && !Double.isNaN(velocity)
                        && velocity < AutoConfig.SPINUP_MIN_TICKS_PER_SEC) {
                    note(nowMs, String.format(
                            "spin-up timeout with the wheel at %.0f ticks/s: shot skipped", velocity));
                    nextStep(nowMs);
                    break;
                }
                note(nowMs, ready ? "fire" : "fire (spin-up timeout)");
                intake.shoot();
                shots++;
                enter(Phase.FEED, nowMs);
                break;
            }
            case FEED:
                if (inPhase >= AutoConfig.FEED_MS) {
                    intake.stop();
                    if (intakeAfterShot) {
                        intakeAfterShot = false;
                        intake.intake();
                        enter(Phase.HOLD_INTAKE, nowMs);
                    } else {
                        nextStep(nowMs);
                    }
                }
                break;
            case HOLD_INTAKE: {
                long hold = leg.action == AutoLeg.Action.INTAKE_GARDEN
                        ? AutoConfig.GARDEN_INTAKE_MS : AutoConfig.FLOWER_INTAKE_MS;
                if (inPhase >= hold || intake.ballCount() >= intake.capacity()) {
                    nextStep(nowMs);
                }
                break;
            }
            case COLLECT:
                collector.update(nowMs);
                if (collector.isDone()) {
                    note(nowMs, "collect " + collector.result() + ", balls " + intake.ballCount());
                    collector = null;
                    if (intake.ballCount() > 0) {
                        emptyRounds = 0;
                        drive(tipShot, nowMs);
                    } else if (++emptyRounds >= AutoConfig.TIP_EMPTY_ROUNDS) {
                        startPark(nowMs);
                    } else {
                        startCollect(nowMs);
                    }
                }
                break;
            case PARK:
                if (!drive.isBusy()) {
                    intake.stop();
                    note(nowMs, "done");
                    phase = Phase.DONE;
                }
                break;
            default:
                break;
        }
    }

    /** Stop everything (OpMode stop). */
    public void stop() {
        abortCurrent();
        drive.stop();
        phase = Phase.DONE;
    }

    private void arrived(long nowMs) {
        switch (leg.action) {
            case SHOOT:
                startShot(false, nowMs);
                break;
            case SHOOT_THEN_INTAKE_FLOWER:
                startShot(true, nowMs);
                break;
            case INTAKE_FLOWER:
            case INTAKE_GARDEN:
                intake.intake();
                enter(Phase.HOLD_INTAKE, nowMs);
                break;
            default:
                nextStep(nowMs);
                break;
        }
    }

    private void startShot(boolean thenIntake, long nowMs) {
        // A robot without a shooter must not feed its hopper into a stopped wheel.
        if (!shooter.available()) {
            note(nowMs, "no shooter: skipping the shot");
            nextStep(nowMs);
            return;
        }
        // Tip game: nothing in the intake means nothing to shoot. Route shots always fire (the
        // preload is not counted by the beam break).
        if (leg == tipShot && intake.ballCount() == 0) {
            nextStep(nowMs);
            return;
        }
        intake.stop();
        intakeAfterShot = thenIntake;
        enter(Phase.SPINUP, nowMs);
    }

    private void nextStep(long nowMs) {
        if (next < legs.size()) {
            drive(legs.get(next++), nowMs);
            return;
        }
        // Route done: tip game if there is time for one more collect + shot, else park.
        if (remainingSec(nowMs) - AutoConfig.PARK_RESERVE_SEC > AutoConfig.TIP_COLLECT_SEC) {
            startCollect(nowMs);
        } else {
            startPark(nowMs);
        }
    }

    private void drive(AutoLeg l, long nowMs) {
        leg = l;
        note(nowMs, "leg: " + l.name);
        if (l.intakeWhileDriving) {
            intake.intake();
        } else {
            intake.stop();
        }
        Pose here = drive.pose();
        if (Math.hypot(l.endX - here.x(), l.endY - here.y()) < ALREADY_THERE_IN) {
            arrived(nowMs);   // Pedro cannot build a zero-length path; the turret does the aiming
            return;
        }
        drive.follow(l.path(here));
        enter(Phase.DRIVE, nowMs);
    }

    private void startCollect(long nowMs) {
        note(nowMs, "tip game: collect");
        intake.intake();
        collector = collectors.create();
        collector.start(nowMs);
        enter(Phase.COLLECT, nowMs);
    }

    private void startPark(long nowMs) {
        leg = park;
        intake.stop();
        Pose here = drive.pose();
        if (Math.hypot(park.endX - here.x(), park.endY - here.y()) >= ALREADY_THERE_IN) {
            drive.follow(park.path(here));
        }
        note(nowMs, "park");
        enter(Phase.PARK, nowMs);
    }

    private void abortCurrent() {
        if (collector != null) {
            collector.stop();
            collector = null;
        }
        intake.stop();
    }

    private void enter(Phase p, long nowMs) {
        phase = p;
        phaseMs = nowMs;
    }

    private void note(long nowMs, String s) {
        log.add(String.format("%5.1fs %s", (nowMs - startMs) / 1000.0, s));
    }

    public double remainingSec(long nowMs) {
        return AutoConfig.AUTO_LENGTH_SEC - (nowMs - startMs) / 1000.0;
    }

    public Phase phase() { return phase; }
    public AutoLeg leg() { return leg; }
    public int shots() { return shots; }
    public List<String> log() { return log; }
}
