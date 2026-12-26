package com.spikes2212.util.localization;

import com.spikes2212.util.localization.poseEstimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;

/**
 * A vendor-agnostic 2D vision pose estimate ready to be fused into a {@link PoseEstimator}.
 */
public record VisionMeasurement(
        Pose2d estimatedPose,
        double timestampSeconds,
        StandardDeviations standardDeviations,
        int tagCount,
        double averageTagDistanceMeters,
        double minTagAmbiguity
) {
}
