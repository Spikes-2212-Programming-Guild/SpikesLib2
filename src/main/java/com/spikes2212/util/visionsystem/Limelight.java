package com.spikes2212.util.visionsystem;

import static edu.wpi.first.units.Units.DegreesPerSecond;

import com.spikes2212.util.localization.VisionMeasurement;
import com.spikes2212.util.localization.VisionStdDevCalculator;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableValue;
import edu.wpi.first.wpilibj.Timer;
import limelight.networktables.AngularVelocity3d;
import limelight.networktables.LimelightPoseEstimator;
import limelight.networktables.LimelightPoseEstimator.EstimationMode;
import limelight.networktables.LimelightSettings;
import limelight.networktables.Orientation3d;
import limelight.networktables.PoseEstimate;
import limelight.results.RawFiducial;

import java.util.Collections;
import java.util.List;
import java.util.Optional;

/**
 * YALL-backed Limelight wrapper supporting both 2D targeting ({@link VisionSystem})
 * and 3D AprilTag localization ({@link VisionPoseSource}) via MegaTag1 or MegaTag2.
 */
public class Limelight implements VisionSystem, VisionPoseSource {

    public enum CamMode {
        VISION_PROCESSOR(0),
        DRIVER_CAMERA(1);

        private final int mode;

        CamMode(int mode) {
            this.mode = mode;
        }

        public int getCamMode() {
            return mode;
        }
    }

    public enum LedMode {
        DEFAULT(0),
        FORCE_OFF(1),
        FORCE_BLINK(2),
        FORCE_ON(3);

        private final int mode;

        LedMode(int mode) {
            this.mode = mode;
        }

        public int getLedMode() {
            return mode;
        }
    }

    private static final String DEFAULT_NAME = "limelight";
    private static final double CONNECTION_TIMEOUT_SECONDS = 1.0;

    private final String name;
    private final limelight.Limelight yallLimelight;
    private final LimelightPoseEstimator poseEstimator;
    private final VisionStdDevCalculator stdDevCalculator;

    private double lastHeartbeatValue = -1.0;
    private double lastHeartbeatTime = -CONNECTION_TIMEOUT_SECONDS;

    public Limelight(String limelightName,
                     EstimationMode estimationMode,
                     VisionStdDevCalculator stdDevCalculator,
                     Pose3d cameraOffset) {
        this.name = limelightName;
        this.yallLimelight = new limelight.Limelight(limelightName);
        this.poseEstimator = yallLimelight.createPoseEstimator(estimationMode);
        this.stdDevCalculator = stdDevCalculator;

        LimelightSettings settings = yallLimelight.getSettings()
                .withLimelightLEDMode(LimelightSettings.LEDMode.PipelineControl);
        if (cameraOffset != null) {
            settings.withCameraOffset(cameraOffset);
        }
        settings.save();
    }

    public Limelight(String limelightName, EstimationMode estimationMode, Pose3d cameraOffset) {
        this(
                limelightName,
                estimationMode,
                estimationMode == EstimationMode.MEGATAG2
                        ? VisionStdDevCalculator.defaultMegaTag2()
                        : VisionStdDevCalculator.defaultMultiTag(),
                cameraOffset
        );
    }

    public Limelight(String limelightName, EstimationMode estimationMode) {
        this(limelightName, estimationMode, null);
    }

    public Limelight(String limelightName) {
        this(limelightName, EstimationMode.MEGATAG2, null);
    }

    public Limelight() {
        this(DEFAULT_NAME);
    }

    /**
     * Exposes the underlying YALL {@link limelight.Limelight} for advanced settings
     * (such as crop windows, IMU modes, or tag filters).
     */
    public limelight.Limelight getYallLimelight() {
        return yallLimelight;
    }

    @Override
    public String getName() {
        return name;
    }

    public NetworkTableEntry getEntry(String key) {
        return yallLimelight.getNTTable().getEntry(key);
    }

    public NetworkTableValue getValue(String key) {
        return getEntry(key).getValue();
    }

    @Override
    public boolean isConnected() {
        double currentHeartbeat = getEntry("hb").getDouble(-1.0);
        if (currentHeartbeat >= 0.0 && currentHeartbeat != lastHeartbeatValue) {
            lastHeartbeatValue = currentHeartbeat;
            lastHeartbeatTime = Timer.getFPGATimestamp();
        }
        return (Timer.getFPGATimestamp() - lastHeartbeatTime) < CONNECTION_TIMEOUT_SECONDS;
    }

    @Override
    public void updateRobotOrientation(Rotation2d robotYaw, double yawRateDegreesPerSec) {
        yallLimelight.getSettings()
                .withRobotOrientation(new Orientation3d(
                        new Rotation3d(0.0, 0.0, robotYaw.getRadians()),
                        new AngularVelocity3d(
                                DegreesPerSecond.of(0.0),
                                DegreesPerSecond.of(0.0),
                                DegreesPerSecond.of(yawRateDegreesPerSec)
                        )
                ))
                .save();
    }

    public void setCameraOffset(Pose3d cameraOffset) {
        yallLimelight.getSettings()
                .withCameraOffset(cameraOffset)
                .save();
    }

    public void setCameraOffset(Transform3d robotToCamera) {
        setCameraOffset(new Pose3d(robotToCamera.getTranslation(), robotToCamera.getRotation()));
    }

    @Override
    public void setThrottle(int throttle) {
        yallLimelight.getSettings()
                .withThrottle(throttle)
                .save();
    }

    @Override
    public List<VisionMeasurement> getMeasurements(ChassisSpeeds robotRelativeSpeeds) {
        Optional<PoseEstimate> estimateOpt = poseEstimator.getPoseEstimate();
        if (estimateOpt.isEmpty()) {
            return Collections.emptyList();
        }

        PoseEstimate estimate = estimateOpt.get();
        if (!estimate.hasData) {
            return Collections.emptyList();
        }

        return stdDevCalculator.createMeasurement(
                estimate.pose.toPose2d(),
                estimate.timestampSeconds,
                estimate.tagCount,
                estimate.avgTagDist,
                estimate.getMinTagAmbiguity(),
                robotRelativeSpeeds
        ).map(List::of).orElse(Collections.emptyList());
    }

    @Override
    public boolean hasTarget() {
        return yallLimelight.getData().targetData.getTargetStatus();
    }

    @Override
    public double getHorizontalOffsetFromTargetInDegrees() {
        return yallLimelight.getData().targetData.getHorizontalOffset();
    }

    public double getHorizontalOffsetFromTargetInPixels() {
        return getEntry("tx0").getDouble(0.0);
    }

    @Override
    public double getVerticalOffsetFromTargetInDegrees() {
        return yallLimelight.getData().targetData.getVerticalOffset();
    }

    public double getVerticalOffsetFromTargetInPixels() {
        return getEntry("ty0").getDouble(0.0);
    }

    @Override
    public double getTargetAreaPercentage() {
        return yallLimelight.getData().targetData.getTargetArea();
    }

    public long getID() {
        return Math.round(yallLimelight.getData().targetData.getAprilTagID());
    }

    public Pose3d getRobotPose() {
        return poseEstimator.getPoseEstimate()
                .filter(estimate -> estimate.hasData)
                .map(estimate -> estimate.pose)
                .orElse(null);
    }

    public double getDistanceFromTag() {
        long targetId = getID();
        for (RawFiducial tag : yallLimelight.getData().getRawFiducials()) {
            if (tag.id == targetId) {
                return tag.distToCamera;
            }
        }
        return -1.0;
    }

    public double getTemperatureCelsius() {
        double[] hw = getEntry("hw").getDoubleArray(new double[0]);
        return hw.length > 0 ? hw[0] : -1.0;
    }

    public int getPipeline() {
        return (int) getEntry("getpipe").getNumber(0);
    }

    public void setPipeline(int number) {
        yallLimelight.getSettings()
                .withPipelineIndex(number)
                .save();
    }

    public double getTargetSkew() {
        return getEntry("ts").getDouble(0.0);
    }

    public double getTargetLatency() {
        return getEntry("tl").getDouble(0.0);
    }

    public double getTargetWidthInPixels() {
        return getEntry("thor").getDouble(0.0);
    }

    public double getTargetHeightInPixels() {
        return getEntry("tvert").getDouble(0.0);
    }

    public void setCamMode(CamMode mode) {
        getEntry("camMode").setNumber(mode.getCamMode());
    }

    public void setLedMode(LedMode mode) {
        getEntry("ledMode").setNumber(mode.getLedMode());
    }

    public void setLedMode(LimelightSettings.LEDMode mode) {
        yallLimelight.getSettings()
                .withLimelightLEDMode(mode)
                .save();
    }

    @Override
    public void update(double dtSeconds) {
    }
}
