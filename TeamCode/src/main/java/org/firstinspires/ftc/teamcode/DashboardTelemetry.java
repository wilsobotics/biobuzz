package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class DashboardTelemetry {
    private static final double FIELD_CENTER_IN = 70.75;
    private static final double ROBOT_SIZE_IN = 18.0;
    private static final double TURRET_LINE_LENGTH_IN = 24.0;

    private final Shooter shooter;
    private final Intake intake;
    private final FtcDashboard dashboard;

    // Loop time tracking: time between successive populate() calls (one per main loop iteration)
    private long lastLoopNanos = 0;
    private double smoothedLoopMs = 0.0;
    private double maxLoopMs = 0.0;
    private int loopCount = 0;

    public DashboardTelemetry(Shooter shooter) {
        this(shooter, null);
    }

    public DashboardTelemetry(Shooter shooter, Intake intake) {
        this.shooter = shooter;
        this.intake = intake;
        this.dashboard = FtcDashboard.getInstance();
    }

    private void populateIntake(TelemetryPacket packet) {
        if (intake == null) {
            return;
        }
        packet.put("intake/available", intake.isAvailable());
        packet.put("intake/fault", intake.getFault());
        packet.put("intake/state", intake.getState() != null ? intake.getState().name() : "NULL");
        packet.put("intake/ballCount", intake.getBallCount());
        packet.put("intake/maxBalls", IntakeConfig.maxBalls);
        packet.put("intake/isFull", intake.isFull());
        packet.put("intake/hasBeamBreak", intake.hasBeamBreak());
        packet.put("intake/beamBroken", intake.isBeamBroken());

        // Rollers only run a velocity target while shooting; otherwise it is plain power (target shown as 0).
        boolean shooting = intake.getState() == Intake.IntakeState.SHOOT;

        if (intake.lowerRoller != null) {
            packet.put("intake/lower/power", intake.lowerRoller.getPower());
            packet.put("intake/lower/velocity", intake.lowerRoller.getVelocity());
            packet.put("intake/lower/targetVelocity", shooting ? IntakeConfig.lowerShootPower * IntakeConfig.lowerMaxVelocity : 0.0);
            packet.put("intake/lower/currentAmps", intake.lowerRoller.getCurrent(CurrentUnit.AMPS));
        }
        if (intake.upperRoller != null) {
            packet.put("intake/upper/power", intake.upperRoller.getPower());
            packet.put("intake/upper/velocity", intake.upperRoller.getVelocity());
            packet.put("intake/upper/targetVelocity", shooting ? -IntakeConfig.upperShootPower * IntakeConfig.upperMaxVelocity : 0.0);
            packet.put("intake/upper/currentAmps", intake.upperRoller.getCurrent(CurrentUnit.AMPS));
        }
        if (intake.door != null) {
            packet.put("intake/doorPos", intake.door.getPosition());
        }
        if (intake.pivot != null) {
            packet.put("intake/pivotPos", intake.pivot.getPosition());
        }
    }

    // Calculates loop time (ms between successive telemetry updates) and sends it to the dashboard
    private void populateLoopTime(TelemetryPacket packet) {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            double loopMs = (now - lastLoopNanos) / 1e6;
            loopCount++;
            // Exponential moving average for a stable readout
            smoothedLoopMs = (loopCount == 1) ? loopMs : smoothedLoopMs * 0.95 + loopMs * 0.05;
            // Running max, decayed slowly so one old hitch doesn't stick forever
            maxLoopMs = Math.max(loopMs, maxLoopMs * 0.995);
            packet.put("loop/timeMs", loopMs);
            packet.put("loop/avgMs", smoothedLoopMs);
            packet.put("loop/maxMs", maxLoopMs);
            packet.put("loop/hz", loopMs > 0 ? 1000.0 / loopMs : 0.0);
        }
        lastLoopNanos = now;
    }

    public void update() {
        TelemetryPacket packet = new TelemetryPacket();
        populate(packet);
        if (dashboard != null) {
            dashboard.sendTelemetryPacket(packet);
        }
    }

    public void populate(TelemetryPacket packet) {
        if (packet == null) {
            return;
        }
        populateLoopTime(packet);
        populateIntake(packet);
        if (shooter == null) {
            return;
        }

        // State
        packet.put("shooter/state", shooter.state != null ? shooter.state.name() : "NULL");

        // Flywheel
        double flywheelVel = shooter.flywheelMotor.getVelocity();
        double flywheelVel2 = shooter.flywheelMotor2.getVelocity();
        packet.put("flywheel/velocity", flywheelVel);
        packet.put("flywheel/velocity2", flywheelVel2);
        packet.put("flywheel/targetVelocity", shooter.targetFlywheelVelocity);
        packet.put("flywheel/error", shooter.targetFlywheelVelocity - flywheelVel);
        packet.put("flywheel/power", shooter.flywheelMotor.getPower());
        packet.put("flywheel/power2", shooter.flywheelMotor2.getPower());
        packet.put("flywheel/currentAmps", shooter.flywheelMotor.getCurrent(CurrentUnit.AMPS));
        packet.put("flywheel/current2Amps", shooter.flywheelMotor2.getCurrent(CurrentUnit.AMPS));

        // Turret
        double rawTurretTicks = shooter.turretEncoder.getCurrentPosition();
        double currentTurretTicks = rawTurretTicks - shooter.turretZeroPos;
        double ticksPerRad = ShooterConstants.TURRET_TICKS_PER_RADIAN;
        double turretLocalRad = Math.abs(ticksPerRad) > 1e-9 ? currentTurretTicks / ticksPerRad : 0.0;
        double targetTurretLocalRad = Math.abs(ticksPerRad) > 1e-9 ? shooter.targetTurretPos / ticksPerRad : 0.0;

        packet.put("turret/rawTicks", rawTurretTicks);
        packet.put("turret/zeroPosTicks", shooter.turretZeroPos);
        packet.put("turret/currentTicks", currentTurretTicks);
        packet.put("turret/targetTicks", shooter.targetTurretPos);
        packet.put("turret/errorTicks", shooter.targetTurretPos - currentTurretTicks);
        packet.put("turret/localAngleDeg", Math.toDegrees(turretLocalRad));
        packet.put("turret/targetLocalAngleDeg", Math.toDegrees(targetTurretLocalRad));
        packet.put("turret/power", shooter.turretServo.getPower());

        // Hood
        packet.put("hood/targetAngleDeg", Math.toDegrees(shooter.hoodAngle));
        packet.put("hood/servoPos", shooter.hoodServo.getPosition());

        // SOTM
        if (shooter.sotm != null) {
            double sotmDist = shooter.sotm.d();
            packet.put("sotm/yawDeg", Math.toDegrees(shooter.sotm.yaw()));
            packet.put("sotm/pitchDeg", Math.toDegrees(shooter.sotm.pitch()));
            packet.put("sotm/velocityInPerSec", shooter.sotm.velocity());
            packet.put("sotm/targetFlywheelVelocity", shooter.velocityToTicks(shooter.sotm.velocity(), shooter.sotm.pitch()));
            packet.put("sotm/distanceIn", sotmDist);
            packet.put("sotm/staticYawDeg", Math.toDegrees(shooter.sotm.staticFieldYaw()));
            if (sotmDist > 1e-6) {
                double staticPitch = shooter.sotm.staticFieldPitch();
                if (Double.isFinite(staticPitch)) {
                    packet.put("sotm/staticPitchDeg", Math.toDegrees(staticPitch));
                }
            }
            packet.put("sotm/goalXIn", shooter.sotm.xG);
            packet.put("sotm/goalYIn", shooter.sotm.yG);
            packet.put("sotm/goalZIn", shooter.sotm.zG);
            packet.put("sotm/robotVxInPerSec", shooter.sotm.vxR);
            packet.put("sotm/robotVyInPerSec", shooter.sotm.vyR);
        }

        // Pose, velocity, active cell, readiness, and field overlay
        if (shooter.localiser != null) {
            try {
                double rx = shooter.localiser.getPositionX();
                double ry = shooter.localiser.getPositionY();
                double headingRad = shooter.localiser.getHeading();
                double vx = shooter.localiser.getVelocityX();
                double vy = shooter.localiser.getVelocityY();
                double activeCellX = shooter.localiser.getCurrentActiveCellX();
                double activeCellY = shooter.localiser.getCurrentActiveCellY();
                double cellZ = shooter.localiser.getCellZ();
                double turretGlobalRad = headingRad + turretLocalRad;
                double targetTurretGlobalRad = headingRad + targetTurretLocalRad;

                packet.put("shooter/readyToShoot", shooter.readyToShoot());
                packet.put("robot/xIn", rx);
                packet.put("robot/yIn", ry);
                packet.put("robot/headingDeg", Math.toDegrees(headingRad));
                packet.put("robot/vxInPerSec", vx);
                packet.put("robot/vyInPerSec", vy);
                packet.put("localisation/activeCellXIn", activeCellX);
                packet.put("localisation/activeCellYIn", activeCellY);
                packet.put("localisation/cellZIn", cellZ);
                packet.put("turret/globalAngleDeg", Math.toDegrees(turretGlobalRad));
                packet.put("turret/targetGlobalAngleDeg", Math.toDegrees(targetTurretGlobalRad));

                double dashRx = pedroToDashX(ry);
                double dashRy = pedroToDashY(rx);
                double dashHeadingRad = pedroToDashAngle(headingRad);
                double dashTurretGlobalRad = pedroToDashAngle(turretGlobalRad);
                double dashTargetTurretGlobalRad = pedroToDashAngle(targetTurretGlobalRad);
                double dashCellX = pedroToDashX(activeCellY);
                double dashCellY = pedroToDashY(activeCellX);

                drawRobotAndTurret(
                        packet.fieldOverlay(),
                        dashRx,
                        dashRy,
                        dashHeadingRad,
                        dashTurretGlobalRad,
                        dashTargetTurretGlobalRad
                );
                packet.fieldOverlay()
                        .setFill("#FB8C00")
                        .fillCircle(dashCellX, dashCellY, 3.0)
                        .setStroke("#FFFFFF")
                        .setStrokeWidth(1)
                        .strokeCircle(dashCellX, dashCellY, 3.0);
            } catch (NullPointerException ignored) {
                // Localiser follower/pose not yet ready
            }
        }
    }

    private void drawRobotAndTurret(
            Canvas field,
            double rx,
            double ry,
            double headingRad,
            double turretGlobalRad,
            double targetTurretGlobalRad
    ) {
        double half = ROBOT_SIZE_IN / 2.0;
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);

        // Four corners of the square robot in local coords: FL, FR, BR, BL
        double[] localX = { half,  half, -half, -half };
        double[] localY = { half, -half, -half,  half };
        double[] fieldX = new double[4];
        double[] fieldY = new double[4];

        for (int i = 0; i < 4; i++) {
            fieldX[i] = rx + localX[i] * cos - localY[i] * sin;
            fieldY[i] = ry + localX[i] * sin + localY[i] * cos;
        }

        // Robot square outline
        field.setStroke("#212121").setStrokeWidth(2);
        field.strokePolygon(fieldX, fieldY);

        // Front edge highlight + orientation line from center to front face
        field.setStroke("#1E88E5").setStrokeWidth(2);
        field.strokeLine(fieldX[0], fieldY[0], fieldX[1], fieldY[1]);
        field.strokeLine(rx, ry, rx + half * cos, ry + half * sin);

        // Target turret angle line from center (thin green)
        field.setStroke("#4CAF50").setStrokeWidth(1);
        field.strokeLine(
                rx,
                ry,
                rx + TURRET_LINE_LENGTH_IN * Math.cos(targetTurretGlobalRad),
                ry + TURRET_LINE_LENGTH_IN * Math.sin(targetTurretGlobalRad)
        );

        // Current turret angle line from center (bold red) + center pivot dot
        field.setStroke("#E53935").setStrokeWidth(2);
        field.strokeLine(
                rx,
                ry,
                rx + TURRET_LINE_LENGTH_IN * Math.cos(turretGlobalRad),
                ry + TURRET_LINE_LENGTH_IN * Math.sin(turretGlobalRad)
        );
        field.setFill("#E53935").fillCircle(rx, ry, 1.5);
    }

    // Pedro field: origin (0, 0) bottom-left, center (70.75, 70.75), +x right, +y up, 0 rad right (CCW+).
    // FTC Dashboard canvas: origin (0, 0) center, +x up, +y left, 0 rad up (CCW+).
    private static double pedroToDashX(double pedroY) {
        return pedroY - FIELD_CENTER_IN;
    }

    private static double pedroToDashY(double pedroX) {
        return FIELD_CENTER_IN - pedroX;
    }

    private static double pedroToDashAngle(double pedroRad) {
        return pedroRad - Math.PI / 2.0;
    }
}
