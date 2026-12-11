package com.spikes2212.util.localization.poseEstimator;

import com.spikes2212.util.localization.VisionMeasurement;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

/**
 * Common interface for robot pose estimators fusing drivetrain odometry and vision measurements.
 */
public interface PoseEstimator {

    Pose2d getPose();

    void resetPose(Pose2d newPose);

    void update();

    void addVisionMeasurement(VisionMeasurement measurement);

    Field2d getField2d();
}
