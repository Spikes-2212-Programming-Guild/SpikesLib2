package com.spikes2212.util.visionsystem;

import com.spikes2212.util.localization.VisionMeasurement;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import java.util.List;

/**
 * A vision source that produces field-relative 2D {@link VisionMeasurement}s for localization.
 */
public interface VisionPoseSource {

    String getName();

    boolean isConnected();

    List<VisionMeasurement> getMeasurements(ChassisSpeeds robotRelativeSpeeds);

    /**
     * Feeds the robot's current heading and yaw rate to cameras that require gyro aiding (e.g. MegaTag2).
     */
    default void updateRobotOrientation(Rotation2d robotYaw, double yawRateDegreesPerSec) {
    }

    /**
     * Sets frame-skipping throttle on cameras that support thermal throttling (e.g. Limelight).
     */
    default void setThrottle(int throttle) {
    }
}
