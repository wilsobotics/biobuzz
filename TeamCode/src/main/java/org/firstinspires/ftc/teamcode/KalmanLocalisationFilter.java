package org.firstinspires.ftc.teamcode;
public class KalmanLocalisationFilter {

    public static class Pose {
        public double x;
        public double y;
        public double heading;

        public Pose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }




    // Fused robot pose
    private Pose fusedPose;

    // Previous PedroPathing pose
    private Pose previousPedro;

    // Covariance (X, Y, Heading)
    private double[] P = {KalmanConfig.INIT_P_X, KalmanConfig.INIT_P_Y, KalmanConfig.INIT_P_HEAD};

    // Process noise (PedroPathing)
    private double[] Q = {KalmanConfig.ODO_Q_X, KalmanConfig.ODO_Q_Y, KalmanConfig.ODO_Q_HEAD};

    // Measurement noise (AprilTags)
    private double[] R = {KalmanConfig.APRIL_R_X, KalmanConfig.APRIL_R_Y, KalmanConfig.APRIL_R_HEAD};

    private boolean initialized = false;

    // Normalize angle to [-PI, PI]
    private double normalize(double angle) {
        return Math.atan2(
                Math.sin(angle),
                Math.cos(angle)
        );
    }

    // Initialize filter
    public void reset(Pose pose) {

        if (pose == null) return;

        fusedPose = new Pose(
                pose.x,
                pose.y,
                normalize(pose.heading)
        );

        previousPedro = new Pose(
                pose.x,
                pose.y,
                normalize(pose.heading)
        );

        P = new double[]{KalmanConfig.INIT_P_X, KalmanConfig.INIT_P_Y, KalmanConfig.INIT_P_HEAD};

        initialized = true;
    }

    // Initialize using PedroPathing
    public void initialize(Pose pedro) {
        reset(pedro);
    }

    // Update using PedroPathing odometry
    public void updatePedro(Pose pedro) {

        if (pedro == null) return;

        if (!initialized) {
            initialize(pedro);
            return;
        }

        // Calculate movement since previous Pedro update
        double dx = pedro.x - previousPedro.x;
        double dy = pedro.y - previousPedro.y;

        double dHeading = normalize(
                pedro.heading - previousPedro.heading
        );

        // Apply Pedro movement to fused estimate
        fusedPose.x += dx;
        fusedPose.y += dy;

        fusedPose.heading = normalize(
                fusedPose.heading + dHeading
        );

        // Increase uncertainty
        for (int i = 0; i < 3; i++) {
            P[i] += Q[i];
        }

        // Save current Pedro pose
        previousPedro = new Pose(
                pedro.x,
                pedro.y,
                normalize(pedro.heading)
        );
    }

    // Update using AprilTag field pose
    public void updateAprilTag(Pose aprilTag) {

        if (!initialized || aprilTag == null) return;

        double[] state = {
                fusedPose.x,
                fusedPose.y,
                fusedPose.heading
        };

        double[] measurement = {
                aprilTag.x,
                aprilTag.y,
                normalize(aprilTag.heading)
        };

        for (int i = 0; i < 3; i++) {

            // Measurement error
            double error = measurement[i] - state[i];

            // Correct heading wraparound
            if (i == 2) {
                error = normalize(error);
            }

            // Kalman gain
            double K = P[i] / (P[i] + R[i]);

            // Correct state
            state[i] += K * error;

            // Normalize heading
            if (i == 2) {
                state[i] = normalize(state[i]);
            }

            // Update covariance
            P[i] *= (1.0 - K);
        }

        fusedPose = new Pose(
                state[0],
                state[1],
                state[2]
        );
    }

    // Get fused pose
    public Pose getPose() {

        if (!initialized) return null;

        return new Pose(
                fusedPose.x,
                fusedPose.y,
                fusedPose.heading
        );
    }

    // Set measurement noise
    public void setAprilTagNoise(
            double xVariance,
            double yVariance,
            double headingVariance
    ) {
        R = new double[]{
                xVariance,
                yVariance,
                headingVariance
        };
    }

    // Set PedroPathing process noise
    public void setPedroNoise(
            double xVariance,
            double yVariance,
            double headingVariance
    ) {
        Q = new double[]{
                xVariance,
                yVariance,
                headingVariance
        };
    }

    // Get current uncertainty
    public double[] getUncertainty() {
        return P.clone();
    }

    public boolean isInitialized() {
        return initialized;
    }
}

