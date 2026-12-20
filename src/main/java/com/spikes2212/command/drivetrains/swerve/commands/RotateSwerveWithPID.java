package com.spikes2212.command.drivetrains.swerve.commands;

import com.spikes2212.command.drivetrains.swerve.SwerveDrivetrain;
import com.spikes2212.control.FeedForwardController;
import com.spikes2212.control.FeedForwardSettings;
import com.spikes2212.control.PIDSettings;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

import java.util.function.Supplier;

/**
 * A command that rotates a YAGSL-backed {@link SwerveDrivetrain} to a target heading (degrees)
 * using closed-loop PID and feedforward control while optionally translating.
 *
 * @see SwerveDrivetrain
 */
public class RotateSwerveWithPID extends Command {

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;
    private static final double DEFAULT_TRANSLATION_SPEED = 0.0;
    private static final boolean DEFAULT_OPEN_LOOP = false;

    protected final PIDSettings pidSettings;
    protected final FeedForwardSettings ffSettings;
    protected final PIDController pidController;
    protected final FeedForwardController ffController;
    protected final Supplier<Double> xSpeed;
    protected final Supplier<Double> ySpeed;
    protected final boolean isFieldRelative;
    protected final boolean isOpenLoop;

    private final SwerveDrivetrain drivetrain;
    private final Supplier<Double> setpoint;

    protected double lastTimeNotOnTarget;

    /**
     * Constructs a {@link RotateSwerveWithPID} command with explicit field-relative and open-loop flags.
     * PID/FF gains should output angular velocity in rad/s from heading error in degrees.
     *
     * @param drivetrain      the swerve drivetrain this command operates on
     * @param setpoint        desired heading angle supplier in degrees
     * @param xSpeed          forward speed supplier (m/s)
     * @param ySpeed          leftward speed supplier (m/s)
     * @param pidSettings     PID settings for heading control
     * @param ffSettings      feedforward settings for heading control
     * @param isFieldRelative whether translation speeds are field-relative
     * @param isOpenLoop      whether drive motors run open-loop
     */
    public RotateSwerveWithPID(SwerveDrivetrain drivetrain,
                               Supplier<Double> setpoint,
                               Supplier<Double> xSpeed,
                               Supplier<Double> ySpeed,
                               PIDSettings pidSettings,
                               FeedForwardSettings ffSettings,
                               boolean isFieldRelative,
                               boolean isOpenLoop) {
        addRequirements(drivetrain);
        this.drivetrain = drivetrain;
        this.setpoint = setpoint;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.xSpeed = xSpeed;
        this.ySpeed = ySpeed;
        this.isFieldRelative = isFieldRelative;
        this.isOpenLoop = isOpenLoop;

        this.pidController = new PIDController(pidSettings.getkP(), pidSettings.getkI(), pidSettings.getkD());
        this.pidController.setIZone(pidSettings.getIZone());
        this.pidController.setTolerance(pidSettings.getTolerance());
        this.pidController.enableContinuousInput(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

        this.ffController = new FeedForwardController(ffSettings);
        this.lastTimeNotOnTarget = 0.0;
    }

    /**
     * Constructs a closed-loop {@link RotateSwerveWithPID} command.
     *
     * @param drivetrain      the swerve drivetrain this command operates on
     * @param setpoint        desired heading angle supplier in degrees
     * @param xSpeed          forward speed supplier (m/s)
     * @param ySpeed          leftward speed supplier (m/s)
     * @param pidSettings     PID settings for heading control
     * @param ffSettings      feedforward settings for heading control
     * @param isFieldRelative whether translation speeds are field-relative
     */
    public RotateSwerveWithPID(SwerveDrivetrain drivetrain,
                               Supplier<Double> setpoint,
                               Supplier<Double> xSpeed,
                               Supplier<Double> ySpeed,
                               PIDSettings pidSettings,
                               FeedForwardSettings ffSettings,
                               boolean isFieldRelative) {
        this(drivetrain, setpoint, xSpeed, ySpeed, pidSettings, ffSettings, isFieldRelative, DEFAULT_OPEN_LOOP);
    }

    /**
     * Constructs a robot-relative, closed-loop {@link RotateSwerveWithPID} command.
     *
     * @param drivetrain  the swerve drivetrain this command operates on
     * @param setpoint    desired heading angle supplier in degrees
     * @param xSpeed      forward speed supplier (m/s)
     * @param ySpeed      leftward speed supplier (m/s)
     * @param pidSettings PID settings for heading control
     * @param ffSettings  feedforward settings for heading control
     */
    public RotateSwerveWithPID(SwerveDrivetrain drivetrain,
                               Supplier<Double> setpoint,
                               Supplier<Double> xSpeed,
                               Supplier<Double> ySpeed,
                               PIDSettings pidSettings,
                               FeedForwardSettings ffSettings) {
        this(drivetrain, setpoint, xSpeed, ySpeed, pidSettings, ffSettings, false, DEFAULT_OPEN_LOOP);
    }

    /**
     * Constructs a {@link RotateSwerveWithPID} command that rotates in place.
     *
     * @param drivetrain  the swerve drivetrain this command operates on
     * @param setpoint    desired heading angle supplier in degrees
     * @param pidSettings PID settings for heading control
     * @param ffSettings  feedforward settings for heading control
     */
    public RotateSwerveWithPID(SwerveDrivetrain drivetrain,
                               Supplier<Double> setpoint,
                               PIDSettings pidSettings,
                               FeedForwardSettings ffSettings) {
        this(
                drivetrain,
                setpoint,
                () -> DEFAULT_TRANSLATION_SPEED,
                () -> DEFAULT_TRANSLATION_SPEED,
                pidSettings,
                ffSettings,
                false,
                DEFAULT_OPEN_LOOP
        );
    }

    /**
     * Resets the on-target wait timer when the command starts.
     */
    @Override
    public void initialize() {
        lastTimeNotOnTarget = Timer.getFPGATimestamp();
    }

    /**
     * Updates gains, calculates the heading command, and drives the drivetrain.
     */
    @Override
    public void execute() {
        ffController.setGains(ffSettings);
        pidController.setPID(pidSettings.getkP(), pidSettings.getkI(), pidSettings.getkD());
        pidController.setIZone(pidSettings.getIZone());
        pidController.setTolerance(pidSettings.getTolerance());

        double currentAngle = drivetrain.getAngle().getDegrees();
        double targetAngle = setpoint.get();
        double rotationOutput = pidController.calculate(currentAngle, targetAngle)
                + ffController.calculate(currentAngle, targetAngle);

        drivetrain.drive(xSpeed.get(), ySpeed.get(), rotationOutput, isFieldRelative, isOpenLoop);
    }

    /**
     * Returns {@code true} once the heading stays within tolerance for {@code waitTime} seconds.
     *
     * @return whether the rotation target has settled
     */
    @Override
    public boolean isFinished() {
        double now = Timer.getFPGATimestamp();
        if (!pidController.atSetpoint()) {
            lastTimeNotOnTarget = now;
        }
        return now - lastTimeNotOnTarget >= pidSettings.getWaitTime();
    }

    /**
     * Stops the drivetrain when the command ends or is interrupted.
     *
     * @param interrupted whether the command was interrupted
     */
    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }
}
