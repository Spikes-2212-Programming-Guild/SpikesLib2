package com.spikes2212.util.localization.poseEstimator;

import com.spikes2212.util.localization.FieldLayout;
import com.spikes2212.util.localization.StandardDeviations;
import com.spikes2212.util.localization.VisionMeasurement;
import com.spikes2212.util.visionsystem.VisionPoseSource;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Fuses differential (tank) drivetrain odometry with one or more {@link VisionPoseSource} cameras.
 */
public class TankPoseEstimator implements PoseEstimator {

    private static final String DEFAULT_TABLE_NAME = "localization";

    private final Supplier<Rotation2d> headingSupplier;
    private final DoubleSupplier leftDistanceMetersSupplier;
    private final DoubleSupplier rightDistanceMetersSupplier;
    private final Supplier<ChassisSpeeds> speedsSupplier;
    private final DifferentialDrivePoseEstimator estimator;
    private final List<VisionPoseSource> cameras;
    private final FieldLayout fieldLayout;
    private final Field2d field2d;

    private final StructPublisher<Pose2d> posePublisher;
    private final StructArrayPublisher<Pose2d> visionPosesPublisher;

    public TankPoseEstimator(String tableName,
                             DifferentialDriveKinematics kinematics,
                             Supplier<Rotation2d> headingSupplier,
                             DoubleSupplier leftDistanceMetersSupplier,
                             DoubleSupplier rightDistanceMetersSupplier,
                             Supplier<ChassisSpeeds> speedsSupplier,
                             Pose2d initialPose,
                             StandardDeviations stateStdDevs,
                             StandardDeviations visionStdDevs,
                             FieldLayout fieldLayout,
                             VisionPoseSource... cameras) {
        this.headingSupplier = headingSupplier;
        this.leftDistanceMetersSupplier = leftDistanceMetersSupplier;
        this.rightDistanceMetersSupplier = rightDistanceMetersSupplier;
        this.speedsSupplier = speedsSupplier;
        this.cameras = new ArrayList<>(List.of(cameras));
        this.fieldLayout = fieldLayout;
        this.field2d = new Field2d();

        this.estimator = new DifferentialDrivePoseEstimator(
                kinematics,
                headingSupplier.get(),
                leftDistanceMetersSupplier.getAsDouble(),
                rightDistanceMetersSupplier.getAsDouble(),
                initialPose,
                stateStdDevs.toMatrix(),
                visionStdDevs.toMatrix()
        );

        NetworkTableInstance nt = NetworkTableInstance.getDefault();
        this.posePublisher = nt.getStructTopic(tableName + "/estimatedPose", Pose2d.struct).publish();
        this.visionPosesPublisher = nt.getStructArrayTopic(tableName + "/visionPoses", Pose2d.struct).publish();
    }

    public TankPoseEstimator(DifferentialDriveKinematics kinematics,
                             Supplier<Rotation2d> headingSupplier,
                             DoubleSupplier leftDistanceMetersSupplier,
                             DoubleSupplier rightDistanceMetersSupplier,
                             Pose2d initialPose,
                             FieldLayout fieldLayout,
                             VisionPoseSource... cameras) {
        this(
                DEFAULT_TABLE_NAME,
                kinematics,
                headingSupplier,
                leftDistanceMetersSupplier,
                rightDistanceMetersSupplier,
                ChassisSpeeds::new,
                initialPose,
                StandardDeviations.DEFAULT_STATE_STD_DEVS,
                StandardDeviations.DEFAULT_VISION_STD_DEVS,
                fieldLayout,
                cameras
        );
    }

    @Override
    public Pose2d getPose() {
        return estimator.getEstimatedPosition();
    }

    @Override
    public void resetPose(Pose2d newPose) {
        estimator.resetPosition(
                headingSupplier.get(),
                leftDistanceMetersSupplier.getAsDouble(),
                rightDistanceMetersSupplier.getAsDouble(),
                newPose
        );
        publishTelemetry(List.of());
    }

    @Override
    public void update() {
        estimator.update(
                headingSupplier.get(),
                leftDistanceMetersSupplier.getAsDouble(),
                rightDistanceMetersSupplier.getAsDouble()
        );

        ChassisSpeeds currentSpeeds = speedsSupplier.get();
        double yawRateDegreesPerSec = Math.toDegrees(currentSpeeds.omegaRadiansPerSecond);
        List<Pose2d> acceptedVisionPoses = new ArrayList<>();

        for (VisionPoseSource camera : cameras) {
            camera.updateRobotOrientation(getPose().getRotation(), yawRateDegreesPerSec);
            if (!camera.isConnected()) {
                continue;
            }
            for (VisionMeasurement measurement : camera.getMeasurements(currentSpeeds)) {
                if (fieldLayout != null && !fieldLayout.isPoseInsideField(measurement.estimatedPose())) {
                    continue;
                }
                addVisionMeasurement(measurement);
                acceptedVisionPoses.add(measurement.estimatedPose());
            }
        }

        publishTelemetry(acceptedVisionPoses);
    }

    @Override
    public void addVisionMeasurement(VisionMeasurement measurement) {
        estimator.addVisionMeasurement(
                measurement.estimatedPose(),
                measurement.timestampSeconds(),
                measurement.standardDeviations().toMatrix()
        );
    }

    @Override
    public Field2d getField2d() {
        return field2d;
    }

    private void publishTelemetry(List<Pose2d> acceptedVisionPoses) {
        Pose2d currentPose = getPose();
        field2d.setRobotPose(currentPose);
        posePublisher.set(currentPose);
        visionPosesPublisher.set(acceptedVisionPoses.toArray(Pose2d[]::new));
    }
}
