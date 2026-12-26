package com.spikes2212.util.localization.poseEstimator;

import com.spikes2212.command.drivetrains.swerve.SwerveDrivetrain;
import com.spikes2212.util.localization.FieldLayout;
import com.spikes2212.util.localization.StandardDeviations;
import com.spikes2212.util.localization.VisionMeasurement;
import com.spikes2212.util.visionsystem.VisionPoseSource;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

import java.util.ArrayList;
import java.util.List;

/**
 * Fuses {@link SwerveDrivetrain} odometry with one or more {@link VisionPoseSource} cameras
 * using WPILib's {@link SwerveDrivePoseEstimator}.
 */
public class SwervePoseEstimator implements PoseEstimator {

    private static final String DEFAULT_TABLE_NAME = "localization";

    private final SwerveDrivetrain drivetrain;
    private final SwerveDrivePoseEstimator estimator;
    private final List<VisionPoseSource> cameras;
    private final FieldLayout fieldLayout;
    private final Field2d field2d;

    private final StructPublisher<Pose2d> posePublisher;
    private final StructArrayPublisher<Pose2d> visionPosesPublisher;

    public SwervePoseEstimator(String tableName,
                               SwerveDrivetrain drivetrain,
                               Pose2d initialPose,
                               StandardDeviations stateStdDevs,
                               StandardDeviations visionStdDevs,
                               FieldLayout fieldLayout,
                               VisionPoseSource... cameras) {
        this.drivetrain = drivetrain;
        this.cameras = new ArrayList<>(List.of(cameras));
        this.fieldLayout = fieldLayout;
        this.field2d = new Field2d();

        this.estimator = new SwerveDrivePoseEstimator(
                drivetrain.getKinematics(),
                drivetrain.getAngle(),
                drivetrain.getSwerveModulePositions(),
                initialPose,
                stateStdDevs.toMatrix(),
                visionStdDevs.toMatrix()
        );

        NetworkTableInstance nt = NetworkTableInstance.getDefault();
        this.posePublisher = nt.getStructTopic(tableName + "/estimatedPose", Pose2d.struct).publish();
        this.visionPosesPublisher = nt.getStructArrayTopic(tableName + "/visionPoses", Pose2d.struct).publish();

        publishTelemetry(List.of());
    }

    public SwervePoseEstimator(SwerveDrivetrain drivetrain,
                               Pose2d initialPose,
                               FieldLayout fieldLayout,
                               VisionPoseSource... cameras) {
        this(
                DEFAULT_TABLE_NAME,
                drivetrain,
                initialPose,
                StandardDeviations.DEFAULT_STATE_STD_DEVS,
                StandardDeviations.DEFAULT_VISION_STD_DEVS,
                fieldLayout,
                cameras
        );
    }

    public SwervePoseEstimator(SwerveDrivetrain drivetrain, VisionPoseSource... cameras) {
        this(drivetrain, new Pose2d(), null, cameras);
    }

    public void addCamera(VisionPoseSource camera) {
        cameras.add(camera);
    }

    /**
     * Throttles all attached cameras (useful in {@code disabledInit()} to keep Limelights cool).
     */
    public void setCameraThrottle(int throttle) {
        for (VisionPoseSource camera : cameras) {
            camera.setThrottle(throttle);
        }
    }

    @Override
    public Pose2d getPose() {
        return estimator.getEstimatedPosition();
    }

    @Override
    public void resetPose(Pose2d newPose) {
        estimator.resetPosition(
                drivetrain.getAngle(),
                drivetrain.getSwerveModulePositions(),
                newPose
        );
        publishTelemetry(List.of());
    }

    @Override
    public void update() {
        Rotation2d currentHeading = drivetrain.getAngle();
        estimator.update(currentHeading, drivetrain.getSwerveModulePositions());

        ChassisSpeeds currentSpeeds = drivetrain.getCurrentSpeeds();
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
