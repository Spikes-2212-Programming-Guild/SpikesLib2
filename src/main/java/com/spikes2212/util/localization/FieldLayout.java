package com.spikes2212.util.localization;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;

import java.util.Optional;

/**
 * Wraps WPILib's {@link AprilTagFieldLayout} with alliance-aware pose flipping and field bounds checks.
 */
public class FieldLayout {

    private static final double HALF_CIRCLE_DEGREES = 180.0;
    private static final double DEFAULT_BOUNDS_MARGIN_METERS = 0.25;

    private final AprilTagFieldLayout layout;

    public FieldLayout(AprilTagFieldLayout layout) {
        this.layout = layout;
    }

    public FieldLayout(AprilTagFields field) {
        this(AprilTagFieldLayout.loadField(field));
    }

    public AprilTagFieldLayout getLayout() {
        return layout;
    }

    public double getFieldLengthMeters() {
        return layout.getFieldLength();
    }

    public double getFieldWidthMeters() {
        return layout.getFieldWidth();
    }

    public Optional<Pose3d> getTagPose(int tagId) {
        return layout.getTagPose(tagId);
    }

    public boolean isPoseInsideField(Pose2d pose, double marginMeters) {
        return pose.getX() >= -marginMeters
                && pose.getX() <= getFieldLengthMeters() + marginMeters
                && pose.getY() >= -marginMeters
                && pose.getY() <= getFieldWidthMeters() + marginMeters;
    }

    public boolean isPoseInsideField(Pose2d pose) {
        return isPoseInsideField(pose, DEFAULT_BOUNDS_MARGIN_METERS);
    }

    public static boolean isRedAlliance() {
        return DriverStation.getAlliance()
                .map(alliance -> alliance == DriverStation.Alliance.Red)
                .orElse(false);
    }

    /**
     * Flips a Blue-origin pose to Red using 180-degree rotational field symmetry.
     */
    public Pose2d flipPoseRotated(Pose2d bluePose) {
        return new Pose2d(
                getFieldLengthMeters() - bluePose.getX(),
                getFieldWidthMeters() - bluePose.getY(),
                bluePose.getRotation().plus(Rotation2d.fromDegrees(HALF_CIRCLE_DEGREES))
        );
    }

    /**
     * Flips a Blue-origin pose to Red by mirroring across the field's X centerline.
     */
    public Pose2d flipPoseMirrored(Pose2d bluePose) {
        return new Pose2d(
                getFieldLengthMeters() - bluePose.getX(),
                bluePose.getY(),
                Rotation2d.fromDegrees(HALF_CIRCLE_DEGREES).minus(bluePose.getRotation())
        );
    }

    /**
     * Converts a Blue-origin pose to the current alliance's side (using rotational symmetry).
     */
    public Pose2d toAlliancePose(Pose2d bluePose) {
        return isRedAlliance() ? flipPoseRotated(bluePose) : bluePose;
    }
}
