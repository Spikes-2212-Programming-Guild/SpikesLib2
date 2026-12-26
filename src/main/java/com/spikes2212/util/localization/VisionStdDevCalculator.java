package com.spikes2212.util.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import java.util.Optional;

/**
 * Filters unreliable vision frames and calculates dynamic {@link StandardDeviations}
 * scaled by tag distance and tag count.
 */
public class VisionStdDevCalculator {

    private static final double DEFAULT_MAX_TAG_DISTANCE_METERS = 4.0;
    private static final double DEFAULT_MAX_AMBIGUITY = 0.3;
    private static final double DEFAULT_MAX_LINEAR_SPEED_MPS = 4.5;
    private static final double DEFAULT_MAX_ANGULAR_SPEED_RAD_PER_SEC = Math.toRadians(360.0);
    private static final double DEFAULT_XY_TRUST_SCALAR = 0.5;
    private static final double DEFAULT_THETA_TRUST_SCALAR = 1.0;

    private final double maxTagDistanceMeters;
    private final double maxAmbiguity;
    private final double maxLinearSpeedMps;
    private final double maxAngularSpeedRadPerSec;
    private final double xyTrustScalar;
    private final double thetaTrustScalar;
    private final boolean ignoreRotation;

    public VisionStdDevCalculator(double maxTagDistanceMeters,
                                  double maxAmbiguity,
                                  double maxLinearSpeedMps,
                                  double maxAngularSpeedRadPerSec,
                                  double xyTrustScalar,
                                  double thetaTrustScalar,
                                  boolean ignoreRotation) {
        this.maxTagDistanceMeters = maxTagDistanceMeters;
        this.maxAmbiguity = maxAmbiguity;
        this.maxLinearSpeedMps = maxLinearSpeedMps;
        this.maxAngularSpeedRadPerSec = maxAngularSpeedRadPerSec;
        this.xyTrustScalar = xyTrustScalar;
        this.thetaTrustScalar = thetaTrustScalar;
        this.ignoreRotation = ignoreRotation;
    }

    /**
     * Default filter tuned for MegaTag2 (ignores vision heading, relies on gyro).
     */
    public static VisionStdDevCalculator defaultMegaTag2() {
        return new VisionStdDevCalculator(
                DEFAULT_MAX_TAG_DISTANCE_METERS,
                DEFAULT_MAX_AMBIGUITY,
                DEFAULT_MAX_LINEAR_SPEED_MPS,
                DEFAULT_MAX_ANGULAR_SPEED_RAD_PER_SEC,
                DEFAULT_XY_TRUST_SCALAR,
                DEFAULT_THETA_TRUST_SCALAR,
                true
        );
    }

    /**
     * Default filter tuned for multi-tag 3D estimators (PhotonVision / MegaTag1).
     */
    public static VisionStdDevCalculator defaultMultiTag() {
        return new VisionStdDevCalculator(
                DEFAULT_MAX_TAG_DISTANCE_METERS,
                DEFAULT_MAX_AMBIGUITY,
                DEFAULT_MAX_LINEAR_SPEED_MPS,
                DEFAULT_MAX_ANGULAR_SPEED_RAD_PER_SEC,
                DEFAULT_XY_TRUST_SCALAR,
                DEFAULT_THETA_TRUST_SCALAR,
                false
        );
    }

    public boolean isReliable(int tagCount,
                              double averageTagDistanceMeters,
                              double minTagAmbiguity,
                              ChassisSpeeds robotSpeeds) {
        if (tagCount <= 0) {
            return false;
        }
        if (averageTagDistanceMeters <= 0.0 || averageTagDistanceMeters > maxTagDistanceMeters) {
            return false;
        }
        if (tagCount == 1 && minTagAmbiguity > maxAmbiguity) {
            return false;
        }
        if (robotSpeeds != null) {
            double linearSpeed = Math.hypot(robotSpeeds.vxMetersPerSecond, robotSpeeds.vyMetersPerSecond);
            double angularSpeed = Math.abs(robotSpeeds.omegaRadiansPerSecond);
            if (linearSpeed > maxLinearSpeedMps || angularSpeed > maxAngularSpeedRadPerSec) {
                return false;
            }
        }
        return true;
    }

    public StandardDeviations calculate(int tagCount, double averageTagDistanceMeters) {
        double distanceSquared = averageTagDistanceMeters * averageTagDistanceMeters;
        double tagCountSquared = Math.max(1, tagCount) * (double) Math.max(1, tagCount);

        double xyStdDev = (xyTrustScalar * distanceSquared) / tagCountSquared;
        if (ignoreRotation) {
            return StandardDeviations.forMegaTag2(xyStdDev);
        }

        double thetaStdDev = (thetaTrustScalar * distanceSquared) / tagCountSquared;
        return StandardDeviations.of(xyStdDev, thetaStdDev);
    }

    /**
     * Validates the raw vision data and builds a {@link VisionMeasurement} if reliable.
     */
    public Optional<VisionMeasurement> createMeasurement(Pose2d estimatedPose,
                                                         double timestampSeconds,
                                                         int tagCount,
                                                         double averageTagDistanceMeters,
                                                         double minTagAmbiguity,
                                                         ChassisSpeeds robotSpeeds) {
        if (estimatedPose == null
                || !isReliable(tagCount, averageTagDistanceMeters, minTagAmbiguity, robotSpeeds)) {
            return Optional.empty();
        }
        StandardDeviations stdDevs = calculate(tagCount, averageTagDistanceMeters);
        return Optional.of(new VisionMeasurement(
                estimatedPose,
                timestampSeconds,
                stdDevs,
                tagCount,
                averageTagDistanceMeters,
                minTagAmbiguity
        ));
    }
}
