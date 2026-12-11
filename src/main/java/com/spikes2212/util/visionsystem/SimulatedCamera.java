package com.spikes2212.util.visionsystem;

import com.spikes2212.util.localization.FieldLayout;
import com.spikes2212.util.localization.VisionMeasurement;
import com.spikes2212.util.localization.VisionStdDevCalculator;
import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;

/**
 * A simulated camera supporting both 2D target tracking ({@link VisionSystem})
 * and AprilTag localization ({@link VisionPoseSource}) with optional noise and latency.
 */
public class SimulatedCamera implements VisionSystem, VisionPoseSource {

    private static final String DEFAULT_NAME = "simulated camera";
    private static final double DEFAULT_HORIZONTAL_FOV_DEGREES = 63.3;
    private static final double DEFAULT_VERTICAL_FOV_DEGREES = 49.7;
    private static final double DEFAULT_MAX_RANGE_METERS = 7.0;
    private static final double DEFAULT_TARGET_AREA_METERS_SQUARED = 0.0272;
    private static final double DEFAULT_TRANSLATION_NOISE_STD_DEV_METERS = 0.02;
    private static final double DEFAULT_ROTATION_NOISE_STD_DEV_DEGREES = 1.0;
    private static final double DEFAULT_LATENCY_SECONDS = 0.03;
    private static final double HALF_DIVISOR = 2.0;
    private static final double FRUSTUM_AREA_MULTIPLIER = 4.0;
    private static final double MAX_PERCENTAGE = 100.0;
    private static final double DEFAULT_VALUE = 0.0;

    private final String name;
    private final Supplier<Pose2d> robotPoseSupplier;
    private final Transform3d robotToCamera;
    private final List<Pose3d> targets;
    private final VisionStdDevCalculator stdDevCalculator;
    private final Random random;

    private final double horizontalFovDegrees;
    private final double verticalFovDegrees;
    private final double maxRangeMeters;
    private final double targetAreaMetersSquared;
    private final double translationNoiseStdDevMeters;
    private final double rotationNoiseStdDevDegrees;
    private final double latencySeconds;

    private boolean hasTarget;
    private double targetX;
    private double targetY;
    private double targetArea;
    private int visibleTagCount;
    private double averageVisibleTagDistance;

    public SimulatedCamera(String name,
                           Supplier<Pose2d> robotPoseSupplier,
                           Transform3d robotToCamera,
                           VisionStdDevCalculator stdDevCalculator,
                           double horizontalFovDegrees,
                           double verticalFovDegrees,
                           double maxRangeMeters,
                           double targetAreaMetersSquared,
                           double translationNoiseStdDevMeters,
                           double rotationNoiseStdDevDegrees,
                           double latencySeconds) {
        this.name = name;
        this.robotPoseSupplier = robotPoseSupplier;
        this.robotToCamera = robotToCamera;
        this.stdDevCalculator = stdDevCalculator;
        this.targets = new ArrayList<>();
        this.random = new Random();
        this.horizontalFovDegrees = horizontalFovDegrees;
        this.verticalFovDegrees = verticalFovDegrees;
        this.maxRangeMeters = maxRangeMeters;
        this.targetAreaMetersSquared = targetAreaMetersSquared;
        this.translationNoiseStdDevMeters = translationNoiseStdDevMeters;
        this.rotationNoiseStdDevDegrees = rotationNoiseStdDevDegrees;
        this.latencySeconds = latencySeconds;
    }

    public SimulatedCamera(String name,
                           Supplier<Pose2d> robotPoseSupplier,
                           Transform3d robotToCamera,
                           FieldLayout fieldLayout) {
        this(
                name,
                robotPoseSupplier,
                robotToCamera,
                VisionStdDevCalculator.defaultMultiTag(),
                DEFAULT_HORIZONTAL_FOV_DEGREES,
                DEFAULT_VERTICAL_FOV_DEGREES,
                DEFAULT_MAX_RANGE_METERS,
                DEFAULT_TARGET_AREA_METERS_SQUARED,
                DEFAULT_TRANSLATION_NOISE_STD_DEV_METERS,
                DEFAULT_ROTATION_NOISE_STD_DEV_DEGREES,
                DEFAULT_LATENCY_SECONDS
        );
        addFieldLayout(fieldLayout);
    }

    public SimulatedCamera(Supplier<Pose2d> robotPoseSupplier, Transform3d robotToCamera) {
        this(
                DEFAULT_NAME,
                robotPoseSupplier,
                robotToCamera,
                VisionStdDevCalculator.defaultMultiTag(),
                DEFAULT_HORIZONTAL_FOV_DEGREES,
                DEFAULT_VERTICAL_FOV_DEGREES,
                DEFAULT_MAX_RANGE_METERS,
                DEFAULT_TARGET_AREA_METERS_SQUARED,
                DEFAULT_TRANSLATION_NOISE_STD_DEV_METERS,
                DEFAULT_ROTATION_NOISE_STD_DEV_DEGREES,
                DEFAULT_LATENCY_SECONDS
        );
    }

    public SimulatedCamera(Supplier<Pose2d> robotPoseSupplier, Transform2d robotToCamera) {
        this(
                robotPoseSupplier,
                new Transform3d(
                        new Translation3d(robotToCamera.getX(), robotToCamera.getY(), DEFAULT_VALUE),
                        new Rotation3d(DEFAULT_VALUE, DEFAULT_VALUE, robotToCamera.getRotation().getRadians())
                )
        );
    }

    public void addFieldLayout(FieldLayout fieldLayout) {
        if (fieldLayout == null) {
            return;
        }
        for (AprilTag tag : fieldLayout.getLayout().getTags()) {
            targets.add(tag.pose);
        }
    }

    public void addTarget(Pose3d targetPose) {
        targets.add(targetPose);
    }

    public void addTarget(Pose2d targetPose) {
        targets.add(new Pose3d(targetPose));
    }

    public void clearTargets() {
        targets.clear();
    }

    @Override
    public String getName() {
        return name;
    }

    @Override
    public boolean isConnected() {
        return true;
    }

    @Override
    public boolean hasTarget() {
        return hasTarget;
    }

    @Override
    public void update(double dtSeconds) {
        Pose3d cameraPose = new Pose3d(robotPoseSupplier.get()).transformBy(robotToCamera);
        double closestDistance = Double.MAX_VALUE;
        boolean found = false;
        double bestTx = DEFAULT_VALUE;
        double bestTy = DEFAULT_VALUE;
        double bestTa = DEFAULT_VALUE;
        int tagCount = 0;
        double totalDistance = 0.0;

        for (Pose3d targetPose : targets) {
            Translation3d relativeTranslation = new Transform3d(cameraPose, targetPose).getTranslation();
            double forwardDistance = relativeTranslation.getX();
            if (forwardDistance <= DEFAULT_VALUE) {
                continue;
            }

            double distance = relativeTranslation.getNorm();
            if (distance > maxRangeMeters) {
                continue;
            }

            double tx = Math.toDegrees(Math.atan2(-relativeTranslation.getY(), forwardDistance));
            double horizontalDistance = Math.hypot(forwardDistance, relativeTranslation.getY());
            double ty = Math.toDegrees(Math.atan2(relativeTranslation.getZ(), horizontalDistance));

            if (Math.abs(tx) <= horizontalFovDegrees / HALF_DIVISOR
                    && Math.abs(ty) <= verticalFovDegrees / HALF_DIVISOR) {
                tagCount++;
                totalDistance += distance;

                if (distance < closestDistance) {
                    closestDistance = distance;
                    found = true;
                    bestTx = tx;
                    bestTy = ty;
                    bestTa = calculateTargetAreaPercentage(distance);
                }
            }
        }

        this.hasTarget = found;
        this.targetX = bestTx;
        this.targetY = bestTy;
        this.targetArea = bestTa;
        this.visibleTagCount = tagCount;
        this.averageVisibleTagDistance = tagCount > 0 ? totalDistance / tagCount : DEFAULT_VALUE;
    }

    @Override
    public List<VisionMeasurement> getMeasurements(ChassisSpeeds robotRelativeSpeeds) {
        update(DEFAULT_DT_SECONDS);
        if (visibleTagCount == 0) {
            return Collections.emptyList();
        }

        Pose2d truePose = robotPoseSupplier.get();
        Pose2d noisyPose = new Pose2d(
                truePose.getX() + random.nextGaussian() * translationNoiseStdDevMeters,
                truePose.getY() + random.nextGaussian() * translationNoiseStdDevMeters,
                truePose.getRotation().plus(
                        Rotation2d.fromDegrees(random.nextGaussian() * rotationNoiseStdDevDegrees)
                )
        );

        double timestamp = Math.max(0.0, Timer.getFPGATimestamp() - latencySeconds);
        return stdDevCalculator.createMeasurement(
                noisyPose,
                timestamp,
                visibleTagCount,
                averageVisibleTagDistance,
                0.0,
                robotRelativeSpeeds
        ).map(List::of).orElse(Collections.emptyList());
    }

    private double calculateTargetAreaPercentage(double distanceMeters) {
        double halfHorizontalFovRad = Math.toRadians(horizontalFovDegrees / HALF_DIVISOR);
        double halfVerticalFovRad = Math.toRadians(verticalFovDegrees / HALF_DIVISOR);
        double frustumArea = FRUSTUM_AREA_MULTIPLIER * distanceMeters * distanceMeters
                * Math.tan(halfHorizontalFovRad) * Math.tan(halfVerticalFovRad);
        if (frustumArea <= DEFAULT_VALUE) {
            return DEFAULT_VALUE;
        }
        return Math.min(MAX_PERCENTAGE, (targetAreaMetersSquared / frustumArea) * MAX_PERCENTAGE);
    }

    @Override
    public double getHorizontalOffsetFromTargetInDegrees() {
        return targetX;
    }

    @Override
    public double getVerticalOffsetFromTargetInDegrees() {
        return targetY;
    }

    @Override
    public double getTargetAreaPercentage() {
        return targetArea;
    }
}
