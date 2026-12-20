package com.spikes2212.command.drivetrains.swerve;

import com.spikes2212.command.DashboardedSubsystem;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import swervelib.parser.SwerveParser;
import yams.mechanisms.config.SwerveDriveConfig;
import yams.mechanisms.swerve.SwerveDrive;
import yams.mechanisms.swerve.SwerveModule;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

import java.io.File;

/**
 * A swerve drivetrain backed by YAGSL's JSON parser and YAMS's {@link SwerveDrive},
 * supporting both real hardware and desktop simulation from a single JSON config directory.
 *
 * @see DashboardedSubsystem
 * @see SwerveDrive
 */
public class SwerveDrivetrain extends DashboardedSubsystem {

    private static final double ZERO_SPEED = 0.0;
    private static final boolean DEFAULT_FIELD_RELATIVE = true;

    private static final int FRONT_LEFT_INDEX = 0;
    private static final int FRONT_RIGHT_INDEX = 1;
    private static final int BACK_LEFT_INDEX = 2;
    private static final int BACK_RIGHT_INDEX = 3;

    private static final String DEFAULT_DEPLOY_FOLDER = "swerve";
    private static final String YAW_KEY = "yaw";
    private static final String FIELD_KEY = "field";

    private final SwerveDrive swerveDrive;
    private final double maxPossibleVelocity;

    /**
     * Constructs a {@link SwerveDrivetrain} from a YAGSL JSON configuration directory.
     *
     * @param namespaceName       the dashboard and YAMS telemetry namespace name
     * @param swerveJsonDirectory the directory containing {@code swervedrive.json} and {@code modules/}
     * @param maxPossibleVelocity the maximum linear chassis speed in meters per second
     * @param initialPose         the robot's starting field pose
     * @param telemetryVerbosity  the YAMS telemetry verbosity level
     */
    public SwerveDrivetrain(String namespaceName,
                            File swerveJsonDirectory,
                            double maxPossibleVelocity,
                            Pose2d initialPose,
                            TelemetryVerbosity telemetryVerbosity) {
        super(namespaceName);
        this.maxPossibleVelocity = maxPossibleVelocity;

        SwerveDriveConfig config = new SwerveDriveConfig()
                .withSubsystem(this)
                .withStartingPose(initialPose)
                .withTelemetry(namespaceName, telemetryVerbosity);

        try {
            SwerveParser.parse(swerveJsonDirectory);
            this.swerveDrive = SwerveParser.createSwerveDrive(config);
        } catch (Exception e) {
            throw new IllegalStateException(
                    "Failed to load YAGSL swerve config from: " + swerveJsonDirectory.getAbsolutePath(),
                    e
            );
        }
    }

    /**
     * Constructs a {@link SwerveDrivetrain} with {@link TelemetryVerbosity#HIGH}.
     *
     * @param namespaceName       the dashboard and telemetry namespace name
     * @param swerveJsonDirectory the directory containing YAGSL JSON files
     * @param maxPossibleVelocity the maximum linear chassis speed in meters per second
     * @param initialPose         the robot's starting field pose
     */
    public SwerveDrivetrain(String namespaceName,
                            File swerveJsonDirectory,
                            double maxPossibleVelocity,
                            Pose2d initialPose) {
        this(namespaceName, swerveJsonDirectory, maxPossibleVelocity, initialPose, TelemetryVerbosity.HIGH);
    }

    /**
     * Constructs a {@link SwerveDrivetrain} starting at the origin with {@link TelemetryVerbosity#HIGH}.
     *
     * @param namespaceName       the dashboard and telemetry namespace name
     * @param swerveJsonDirectory the directory containing YAGSL JSON files
     * @param maxPossibleVelocity the maximum linear chassis speed in meters per second
     */
    public SwerveDrivetrain(String namespaceName, File swerveJsonDirectory, double maxPossibleVelocity) {
        this(namespaceName, swerveJsonDirectory, maxPossibleVelocity, new Pose2d(), TelemetryVerbosity.HIGH);
    }

    /**
     * Constructs a {@link SwerveDrivetrain} from a folder inside WPILib's deploy directory
     * (for example {@code src/main/deploy/swerve}).
     *
     * @param namespaceName       the dashboard and telemetry namespace name
     * @param deployFolderName    the subfolder name under {@link Filesystem#getDeployDirectory()}
     * @param maxPossibleVelocity the maximum linear chassis speed in meters per second
     * @param initialPose         the robot's starting field pose
     */
    public SwerveDrivetrain(String namespaceName,
                            String deployFolderName,
                            double maxPossibleVelocity,
                            Pose2d initialPose) {
        this(
                namespaceName,
                new File(Filesystem.getDeployDirectory(), deployFolderName),
                maxPossibleVelocity,
                initialPose
        );
    }

    /**
     * Constructs a {@link SwerveDrivetrain} from {@code deploy/swerve} starting at the origin.
     *
     * @param namespaceName       the dashboard and telemetry namespace name
     * @param maxPossibleVelocity the maximum linear chassis speed in meters per second
     */
    public SwerveDrivetrain(String namespaceName, double maxPossibleVelocity) {
        this(namespaceName, DEFAULT_DEPLOY_FOLDER, maxPossibleVelocity, new Pose2d());
    }

    /**
     * Drives the robot field-relative with linear and rotational speeds.
     *
     * @param xSpeed        forward speed in meters per second
     * @param ySpeed        leftward speed in meters per second
     * @param rotationSpeed counter-clockwise angular speed in radians per second
     */
    public void drive(double xSpeed, double ySpeed, double rotationSpeed) {
        drive(xSpeed, ySpeed, rotationSpeed, DEFAULT_FIELD_RELATIVE);
    }

    /**
     * Drives the robot with linear and rotational speeds.
     *
     * @param xSpeed        forward speed in meters per second
     * @param ySpeed        leftward speed in meters per second
     * @param rotationSpeed counter-clockwise angular speed in radians per second
     * @param fieldRelative whether translation is field-relative
     */
    public void drive(double xSpeed, double ySpeed, double rotationSpeed, boolean fieldRelative) {
        drive(new ChassisSpeeds(xSpeed, ySpeed, rotationSpeed), fieldRelative);
    }

    /**
     * Drives the robot using {@link ChassisSpeeds}.
     *
     * @param speeds        the desired chassis speeds
     * @param fieldRelative whether {@code speeds} is field-relative
     */
    public void drive(ChassisSpeeds speeds, boolean fieldRelative) {
        if (fieldRelative) {
            swerveDrive.setFieldRelativeChassisSpeeds(speeds);
        } else {
            swerveDrive.setRobotRelativeChassisSpeeds(speeds);
        }
    }

    /**
     * Discretizes and drives the robot using {@link ChassisSpeeds}.
     *
     * @param speeds        the desired chassis speeds
     * @param fieldRelative whether {@code speeds} is field-relative
     * @param timeStep      discretization period in seconds
     */
    public void drive(ChassisSpeeds speeds, boolean fieldRelative, double timeStep) {
        drive(ChassisSpeeds.discretize(speeds, timeStep), fieldRelative);
    }

    /**
     * Commands the individual swerve module states directly.
     *
     * @param desiredStates target states in FL, FR, BL, BR order
     */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        swerveDrive.setSwerveModuleStates(desiredStates);
    }

    /**
     * Stops all swerve module motion.
     */
    public void stop() {
        drive(ZERO_SPEED, ZERO_SPEED, ZERO_SPEED, false);
    }

    /**
     * Locks the wheels into an X-formation to resist pushing.
     */
    public void lockPose() {
        swerveDrive.lockPose();
    }

    /**
     * Resets the odometry heading to zero while preserving the robot's current X/Y position.
     */
    public void resetAngleSensor() {
        swerveDrive.resetOdometry(new Pose2d(swerveDrive.getPose().getTranslation(), new Rotation2d()));
    }

    /**
     * Resets field-relative heading to match the robot's current orientation.
     */
    public void resetFieldRelativity() {
        resetAngleSensor();
    }

    /**
     * Returns the current robot heading from odometry.
     *
     * @return the robot heading
     */
    public Rotation2d getAngle() {
        return swerveDrive.getPose().getRotation();
    }

    /**
     * Returns the current estimated robot pose maintained by YAMS.
     *
     * @return the estimated {@link Pose2d}
     */
    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    /**
     * Resets YAMS's odometry to the given field pose.
     *
     * @param newPose the new {@link Pose2d}
     */
    public void resetPose(Pose2d newPose) {
        swerveDrive.resetOdometry(newPose);
    }

    /**
     * Adds a vision measurement directly into YAMS's internal pose estimator.
     *
     * @param robotPose             the vision-estimated field pose
     * @param timestampSeconds      the capture timestamp in FPGA seconds
     * @param visionMeasurementStds the X, Y, and theta standard deviations
     */
    public void addVisionMeasurement(Pose2d robotPose,
                                     double timestampSeconds,
                                     Matrix<N3, N1> visionMeasurementStds) {
        swerveDrive.addVisionMeasurement(robotPose, timestampSeconds, visionMeasurementStds);
    }

    /**
     * Returns the current robot-relative chassis speeds.
     *
     * @return robot-relative {@link ChassisSpeeds}
     */
    public ChassisSpeeds getCurrentSpeeds() {
        return swerveDrive.getRobotRelativeSpeed();
    }

    /**
     * Returns the current field-relative chassis speeds.
     *
     * @return field-relative {@link ChassisSpeeds}
     */
    public ChassisSpeeds getFieldRelativeSpeeds() {
        return swerveDrive.getFieldRelativeSpeed();
    }

    /**
     * Returns the drivetrain kinematics.
     *
     * @return the {@link SwerveDriveKinematics}
     */
    public SwerveDriveKinematics getKinematics() {
        return swerveDrive.getKinematics();
    }

    /**
     * Returns the current swerve module positions.
     *
     * @return array of {@link SwerveModulePosition} in FL, FR, BL, BR order
     */
    public SwerveModulePosition[] getSwerveModulePositions() {
        return swerveDrive.getModulePositions();
    }

    /**
     * Returns the current swerve module states.
     *
     * @return array of {@link SwerveModuleState} in FL, FR, BL, BR order
     */
    public SwerveModuleState[] getCurrentModuleStates() {
        return swerveDrive.getModuleStates();
    }

    /**
     * Returns YAMS's underlying swerve modules.
     *
     * @return array of {@link SwerveModule} in FL, FR, BL, BR order
     */
    public SwerveModule[] getModules() {
        return swerveDrive.getModules();
    }

    /**
     * Returns the front-left YAMS module.
     *
     * @return the front-left {@link SwerveModule}
     */
    public SwerveModule getFrontLeftModule() {
        return getModules()[FRONT_LEFT_INDEX];
    }

    /**
     * Returns the front-right YAMS module.
     *
     * @return the front-right {@link SwerveModule}
     */
    public SwerveModule getFrontRightModule() {
        return getModules()[FRONT_RIGHT_INDEX];
    }

    /**
     * Returns the back-left YAMS module.
     *
     * @return the back-left {@link SwerveModule}
     */
    public SwerveModule getBackLeftModule() {
        return getModules()[BACK_LEFT_INDEX];
    }

    /**
     * Returns the back-right YAMS module.
     *
     * @return the back-right {@link SwerveModule}
     */
    public SwerveModule getBackRightModule() {
        return getModules()[BACK_RIGHT_INDEX];
    }

    /**
     * Returns YAMS's {@link Field2d} widget.
     *
     * @return the {@link Field2d} instance
     */
    public Field2d getField2d() {
        return swerveDrive.getField2d();
    }

    /**
     * Returns the configured maximum linear velocity in meters per second.
     *
     * @return maximum linear velocity (m/s)
     */
    public double getMaxPossibleVelocity() {
        return maxPossibleVelocity;
    }

    /**
     * Exposes the underlying YAMS {@link SwerveDrive} for PathPlanner, {@code SwerveInputStream},
     * or advanced YAMS options.
     *
     * @return the wrapped {@link SwerveDrive}
     */
    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    /**
     * Updates the dashboard namespace and YAMS odometry/telemetry every loop.
     */
    @Override
    public void periodic() {
        super.periodic();
        swerveDrive.updateTelemetry();
    }

    /**
     * Steps YAMS's simulated motors and module physics during desktop simulation.
     */
    @Override
    public void simulationPeriodic() {
        swerveDrive.simIterate();
    }

    /**
     * Registers yaw and field telemetry on the subsystem's dashboard namespace.
     */
    @Override
    public void configureDashboard() {
        namespace.putNumber(YAW_KEY, () -> getAngle().getDegrees());
        namespace.putData(FIELD_KEY, getField2d());
    }
}
