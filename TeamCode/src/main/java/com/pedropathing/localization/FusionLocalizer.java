package com.pedropathing.localization;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Velocity;
import com.pedropathing.math.Twist;

import java.util.NavigableMap;
import java.util.TreeMap;

public class FusionLocalizer implements Localizer {
    private static class KalmanState {
        Pose pose;
        Velocity twist;
        Pose relativeTransform;
        Matrix covariance;

        public KalmanState(Pose pose, Velocity twist, Pose relativeTransform, Matrix covariance) {
            this.pose = pose;
            this.twist = twist;
            this.relativeTransform = relativeTransform;
            this.covariance = covariance;
        }
    }

    public static double EPSILON = 1e-6; //floor for covariance matrices
    private final Localizer deadReckoning;
    private Pose currentRawPose;
    private Pose currentPosition;
    private Velocity currentVelocity;
    private Pose currentRelativeTransform;
    private Matrix P; //State Covariance
    private final Matrix Q; //Process Noise Covariance
    private final Matrix R; //Measurement Noise Covariance
    private long lastUpdateTime = -1;
    private final NavigableMap<Long, KalmanState> history = new TreeMap<>();
    private final int bufferSize;

    public FusionLocalizer(
            Localizer deadReckoning,
            Pose initialCovariance,
            Pose processVariance,
            Pose measurementVariance,
            int bufferSize
    ) {
        this.deadReckoning = deadReckoning;
        this.currentPosition = Pose.zero();
        currentRawPose = Pose.zero();

        //Standard Deviations for Kalman Filter
        this.P = Matrix.diag(
                Math.max(initialCovariance.x(), EPSILON),
                Math.max(initialCovariance.y(), EPSILON),
                Math.max(initialCovariance.heading(), EPSILON)
        );
        this.Q = Matrix.diag(
                Math.max(processVariance.x(), EPSILON),
                Math.max(processVariance.y(), EPSILON),
                Math.max(processVariance.heading(), EPSILON)
        );
        this.R = Matrix.diag(
                Math.max(measurementVariance.x(), EPSILON),
                Math.max(measurementVariance.y(), EPSILON),
                Math.max(measurementVariance.heading(), EPSILON)
        );
        this.bufferSize = bufferSize;
        history.put(0L, new KalmanState(currentPosition, Velocity.zero(), currentRawPose, P));
    }

    @Override
    public void update() {
        //Updates odometry
        deadReckoning.update();
        long now = System.nanoTime();
        double dt = lastUpdateTime < 0 ? 0 : (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        //Updates twist, note that the dead reckoning localizer returns world-frame twist
        currentVelocity = deadReckoning.velocity();

        //Update the pose estimate based on dead reckoning pose transformation
        Pose rawPose = deadReckoning.pose();
        currentRelativeTransform = compose(invert(currentRawPose), rawPose);

        //Update Kalman states
        P = updateCovariance(P, currentPosition, currentVelocity, dt);
        currentPosition = compose(currentPosition, currentRelativeTransform);
        currentRawPose = rawPose;

        history.put(now, new KalmanState(currentPosition, currentVelocity, currentRelativeTransform, P));
        if (history.size() > bufferSize) history.pollFirstEntry();
    }

    /**
     * Consider the system xₖ₊₁ = xₖ + (f(xₖ, uₖ) + wₖ) * Δt.
     * <p>
     * wₖ is the noise in the system caused by sensor uncertainty, a zero-mean random vector with covariance Q.
     * <p>
     * The Kalman Filter update step is given by:
     * <pre>
     *     Pₖ₊₁ = F * Pₖ * Fᵀ + G * Q * Gᵀ
     * </pre>
     * Here F and G represent the State Transition Matrix and Control-to-State Matrix respectively.
     * <p>
     * The State Transition Matrix F is given by I + ∂f/∂x.
     * We computed our twist integration using a first-order forward-Euler approximation.
     * Therefore, f only depends on the twist, not on x, so ∂f/∂x = 0 and F = I.
     * <p>
     * The Control-to-State Matrix G is given by ∂xₖ₊₁ / ∂wₖ.
     * Here this is simply I * Δt.
     * <p>
     * The Kalman update is Pₖ₊₁ = F * Pₖ * Fᵀ + G * Q * Gᵀ.
     * With F = I and G = I * Δt, we get Pₖ₊₁ = Q * Δt².
     *
     * @param dt the time step Δt in seconds
     */
    private Matrix updateCovariance(Matrix P, Pose pose, Velocity twist, double dt) {
        Twist bodyTwist = twist.toTwist(pose.heading());
        double dist_x = Math.abs(bodyTwist.vx * dt);
        double dist_y = Math.abs(bodyTwist.vy * dt);
        double dist_theta = Math.abs(bodyTwist.omega * dt);

        double q_x = Q.get(0, 0);
        double q_y = Q.get(1, 1);
        double q_theta = Q.get(2, 2);

        Matrix bodyQ = Matrix.diag(
                dist_x * q_x,
                dist_y * q_y,
                dist_theta * q_theta
        );

        Matrix rotation = Matrix.rotationTransform(pose.heading());
        Matrix worldQ = rotation.times(bodyQ).times(rotation.transpose());
        P = P.plus(worldQ);
        P = P.clampDiagonals(EPSILON);
        return P;
    }

    private KalmanState getKalmanState() {
        return new KalmanState(currentPosition, currentVelocity, currentRelativeTransform, P);
    }


    /**
     * Adds a vision measurement using the default measurement variance
     * @param measuredPose the measured position by the camera, enter NaN to a specific axis if the camera couldn't measure that axis
     * @param timestamp the timestamp of the measurement
     */
    public void addMeasurement(Pose measuredPose, long timestamp) {
        addMeasurement(measuredPose, timestamp, null);
    }

    /**
     * Adds a vision measurement with a custom variance for this specific measurement
     * @param measuredPose the measured position by the camera, enter NaN to a specific axis if the camera couldn't measure that axis
     * @param timestamp the timestamp of the measurement
     * @param measurementVariance the variance for this specific measurement (x, y, heading), or null to use the default
     */
    public void addMeasurement(Pose measuredPose, long timestamp, Pose measurementVariance) {
        Matrix measurementR = measurementVariance == null ? R :
                Matrix.diag(measurementVariance.x(), measurementVariance.y(), measurementVariance.heading());
        measurementR = measurementR.clampDiagonals(EPSILON);
        // Reject if timestamp is outside our poseHistory time window
        if (history.isEmpty() || timestamp < history.firstKey() || timestamp > history.lastKey())
            return;

        KalmanState interpolatedData = interpolate(timestamp);
        if (interpolatedData == null) interpolatedData = getKalmanState();
        Pose pastPose = interpolatedData.pose;

        if (pastPose == null)
            pastPose = currentPosition;

        // Measurement residual y = z - x
        boolean measX = !Double.isNaN(measuredPose.x());
        boolean measY = !Double.isNaN(measuredPose.y());
        boolean measH = !Double.isNaN(measuredPose.heading());

        Matrix y = new Matrix(new double[][]{
                {measX ? measuredPose.x() - pastPose.x() : 0},
                {measY ? measuredPose.y() - pastPose.y() : 0},
                {measH ? Angle.normalizeSigned(measuredPose.heading() - pastPose.heading()) : 0}
        });

        // Measurement mask M
        Matrix M = Matrix.diag(
                measX ? 1 : 0,
                measY ? 1 : 0,
                measH ? 1 : 0
        );

        // Covariance at measurement time
        Matrix Pm = interpolatedData.covariance;

        // Innovation covariance S = P + R
        Matrix S = Pm.plus(measurementR);

        // Apply gain K = P * (P + R)^(-1)
        Matrix S_inv = invert(S);
        if (S_inv == null) return;
        Matrix K = Pm.times(S_inv);

        // Apply mask
        K = M.times(K);
        y = M.times(y);

        // State update
        Matrix Ky = K.times(y);
        Pose updatedPast = new Pose(
                pastPose.x() + Ky.get(0, 0),
                pastPose.y() + Ky.get(1, 0),
                Angle.normalize(pastPose.heading() + Ky.get(2, 0))
        );

        // Joseph-form covariance update
        Matrix I = Matrix.identity(3);
        Matrix IK = I.minus(K);
        Matrix cov = IK.times(Pm).times(IK.transpose()).plus(K.times(measurementR).times(K.transpose()));
        cov = cov.clampDiagonals(EPSILON);
        history.put(timestamp, new KalmanState(updatedPast, interpolatedData.twist, interpolatedData.relativeTransform, cov));

        // Forward propagate pose + covariance
        long prevTime = timestamp;
        Pose prevPose = updatedPast;

        for (NavigableMap.Entry<Long, KalmanState> entry : history.tailMap(timestamp, false).entrySet()) {
            long t = entry.getKey();
            Velocity twist = entry.getValue().twist;
            if (twist == null) twist = velocity();

            double dt = (t - prevTime) / 1e9;

            Pose relativeTransform = entry.getValue().relativeTransform;
            cov = updateCovariance(cov, prevPose, twist, dt);
            prevPose = compose(prevPose, relativeTransform);
            history.put(t, new KalmanState(prevPose, twist, entry.getValue().relativeTransform, cov));
            prevTime = t;
        }

        currentPosition = history.lastEntry().getValue().pose;
        P = history.lastEntry().getValue().covariance;
    }

    private KalmanState interpolate(long timestamp) {
        Long lowerKey = history.floorKey(timestamp);
        Long upperKey = history.ceilingKey(timestamp);

        if (lowerKey == null || upperKey == null) return null;
        if (lowerKey.equals(upperKey)) return history.get(lowerKey);

        KalmanState lower = history.get(lowerKey);
        KalmanState upper = history.get(upperKey);
        double ratio = (double) (timestamp - lowerKey) / (upperKey - lowerKey);
        Velocity v = lower.twist.scale(1 - ratio).plus(upper.twist.scale(ratio));
        return new KalmanState(Pose.interpolate(lower.pose, upper.pose, ratio), v,
                interpolateTransform(lower.relativeTransform, upper.relativeTransform, ratio), lower.covariance);
    }

    public static Pose invert(Pose pose) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());

        double x = -pose.x() * cos - pose.y() * sin;
        double y =  pose.x() * sin - pose.y() * cos;
        double h = -pose.heading();

        return new Pose(x, y, h);
    }

    public static Pose compose(Pose a, Pose b) {
        double cos = Math.cos(a.heading());
        double sin = Math.sin(a.heading());

        double x = a.x() + b.x() * cos - b.y() * sin;
        double y = a.y() + b.x() * sin + b.y() * cos;
        double h = Angle.normalize(a.heading() + b.heading());

        return new Pose(x, y, h);
    }

    public static Pose interpolateTransform(Pose a, Pose b, double ratio) {
        //Linear interpolation in twist space
        double dx = a.x() + ratio * (b.x() - a.x());
        double dy = a.y() + ratio * (b.y() - a.y());
        double headingDiff = Angle.smallestDifference(b.heading(), a.heading());
        double dtheta = Angle.normalize(a.heading() + ratio * headingDiff);

        //Exponential map back to SE(2)
        double eps = 1e-4;
        double x, y;

        if (Math.abs(dtheta) < eps) {
            // Pure translation (small-angle approximation)
            x = dx;
            y = dy;
        } else {
            //twist integration
            double sinT = Math.sin(dtheta);
            double cosT = Math.cos(dtheta);
            double v = sinT / dtheta;
            double w = (1 - cosT) / dtheta;

            x = v * dx - w * dy;
            y = w * dx + v * dy;
        }

        return new Pose(x, y, dtheta);
    }

    private static Matrix invert(Matrix matrix) {
        try {
            return matrix.invert();
        } catch (IllegalArgumentException singular) {
            return null;
        }
    }

    @Override
    public MotionState state() {
        return deadReckoning.state().withPose(currentPosition);
    }

    @Override
    public void reset() {
        deadReckoning.reset();
        resetHistory(deadReckoning.pose());
    }

    @Override
    public void setPose(Pose pose) {
        deadReckoning.setPose(pose);
        resetHistory(pose);
    }

    private void resetHistory(Pose pose) {
        history.clear();
        currentPosition = currentRawPose = pose;
        currentVelocity = Velocity.zero();
        history.put(0L, new KalmanState(pose, currentVelocity, Pose.zero(), P));
    }
}
