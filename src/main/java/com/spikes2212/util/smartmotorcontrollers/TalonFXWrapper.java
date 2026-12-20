package com.spikes2212.util.smartmotorcontrollers;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.spikes2212.control.FeedForwardSettings;
import com.spikes2212.control.PIDSettings;
import com.spikes2212.control.TrapezoidProfileSettings;
import com.spikes2212.util.UnifiedControlMode;

/**
 * A {@link SmartMotorController} representation of a {@link TalonFX} motor controller.
 *
 * @author Camellia Lami
 * @see SmartMotorController
 */
public class TalonFXWrapper implements SmartMotorController {

    private static final String DEFAULT_CANBUS_NAME = "";
    private static final double DEFAULT_ACCELERATION = 0.0;
    private static final double UNIT_CONVERSION_NUMERATOR = 1.0;

    /**
     * The TalonFX motor controller.
     */
    protected final TalonFX talonFX;

    /**
     * The closed loop configurations of the talon.
     */
    protected final Slot0Configs closedLoopConfig;

    /**
     * The talon configurations which affect motor output.
     */
    protected final MotorOutputConfigs motorOutputConfigs;

    /**
     * Constructs a new instance of {@link TalonFXWrapper}.
     *
     * @param deviceId the talon's CAN ID
     * @param canbus   the {@link CANBus} which the talon runs on
     */
    public TalonFXWrapper(int deviceId, CANBus canbus) {
        talonFX = new TalonFX(deviceId, canbus);
        closedLoopConfig = new Slot0Configs();
        motorOutputConfigs = new MotorOutputConfigs();
    }

    /**
     * Constructs a new instance of {@link TalonFXWrapper}.
     *
     * @param deviceId the talon's CAN ID
     * @param canbus   the name of the CAN bus which the talon runs on
     */
    public TalonFXWrapper(int deviceId, String canbus) {
        this(deviceId, new CANBus(canbus));
    }

    /**
     * Constructs a new instance of {@link TalonFXWrapper} on the platform default CAN bus.
     *
     * @param deviceId the talon's CAN ID
     */
    public TalonFXWrapper(int deviceId) {
        this(deviceId, new CANBus(DEFAULT_CANBUS_NAME));
    }

    /**
     * Resets the talon to factory default configurations and sets neutral mode to coast.
     */
    public void restoreFactoryDefaults() {
        talonFX.getConfigurator().apply(new TalonFXConfiguration());
        motorOutputConfigs.withInverted(InvertedValue.CounterClockwise_Positive);
        setIdleMode(NeutralModeValue.Coast);
    }

    /**
     * Sets the neutral (idle) mode of the motor controller.
     *
     * @param neutralModeValue the desired {@link NeutralModeValue}
     */
    public void setIdleMode(NeutralModeValue neutralModeValue) {
        talonFX.getConfigurator().apply(motorOutputConfigs.withNeutralMode(neutralModeValue));
    }

    /**
     * Returns the talon's {@link TalonFXConfigurator}.
     *
     * @return the configurator instance
     */
    public TalonFXConfigurator getConfigurator() {
        return talonFX.getConfigurator();
    }

    /**
     * Configures the closed-loop PID gains in Slot 0.
     *
     * @param pidSettings the PID gains to apply
     */
    @Override
    public void configurePID(PIDSettings pidSettings) {
        closedLoopConfig.kP = pidSettings.getkP();
        closedLoopConfig.kI = pidSettings.getkI();
        closedLoopConfig.kD = pidSettings.getkD();
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    /**
     * Configures the feedforward gains and sign/gravity types in Slot 0.
     *
     * @param feedForwardSettings the feedforward settings to apply
     */
    @Override
    public void configureFF(FeedForwardSettings feedForwardSettings) {
        closedLoopConfig.kS = feedForwardSettings.getkS();
        closedLoopConfig.kV = feedForwardSettings.getkV();
        closedLoopConfig.kA = feedForwardSettings.getkA();
        closedLoopConfig.kG = feedForwardSettings.getkG();
        StaticFeedforwardSignValue kSType;
        GravityTypeValue kGType;
        switch (feedForwardSettings.getControlMode()) {
            case LINEAR_POSITION -> {
                kSType = StaticFeedforwardSignValue.UseClosedLoopSign;
                kGType = GravityTypeValue.Elevator_Static;
            }
            case ANGULAR_POSITION -> {
                kSType = StaticFeedforwardSignValue.UseClosedLoopSign;
                kGType = GravityTypeValue.Arm_Cosine;
            }
            case LINEAR_VELOCITY -> {
                kSType = StaticFeedforwardSignValue.UseVelocitySign;
                kGType = GravityTypeValue.Elevator_Static;
            }
            case ANGULAR_VELOCITY -> {
                kSType = StaticFeedforwardSignValue.UseVelocitySign;
                kGType = GravityTypeValue.Arm_Cosine;
            }
            default -> throw new IllegalArgumentException("Invalid feed forward type!");
        }
        closedLoopConfig.withStaticFeedforwardSign(kSType);
        closedLoopConfig.withGravityType(kGType);
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    /**
     * Configures the Motion Magic cruise velocity, acceleration, and jerk settings.
     *
     * @param trapezoidProfileSettings the profile constraints to apply
     */
    @Override
    public void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings) {
        MotionMagicConfigs config = new MotionMagicConfigs();
        config.MotionMagicAcceleration = trapezoidProfileSettings.getMaxAcceleration();
        config.MotionMagicCruiseVelocity = trapezoidProfileSettings.getMaxVelocity();
        config.MotionMagicJerk = trapezoidProfileSettings.getCurve();
        talonFX.getConfigurator().apply(config);
    }

    /**
     * Sets the integrated sensor position.
     *
     * @param position the new sensor position
     */
    @Override
    public void setPosition(double position) {
        talonFX.setPosition(position);
    }

    /**
     * Runs the requested control mode with the given setpoint and optional periodic reconfiguration.
     *
     * @param controlMode              the loop's control mode
     * @param setpoint                 the loop's target
     * @param pidSettings              the PID constants
     * @param feedForwardSettings      the feedforward gains
     * @param trapezoidProfileSettings the trapezoid profile settings
     * @param updatePeriodically       whether to re-apply the loop settings every call
     */
    @Override
    public void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                       FeedForwardSettings feedForwardSettings, TrapezoidProfileSettings trapezoidProfileSettings,
                       boolean updatePeriodically) {
        if (updatePeriodically) configureLoop(pidSettings, feedForwardSettings, trapezoidProfileSettings);
        ControlRequest request = switch (controlMode) {
            case CURRENT -> new TorqueCurrentFOC(setpoint);
            case PERCENT_OUTPUT -> new DutyCycleOut(setpoint);
            case TRAPEZOID_PROFILE -> new MotionMagicDutyCycle(setpoint);
            case VOLTAGE -> new VoltageOut(setpoint);
            case VELOCITY -> new VelocityDutyCycle(setpoint);
            case POSITION -> new PositionDutyCycle(setpoint);
        };
        talonFX.setControl(request);
    }

    /**
     * Runs the requested control mode without trapezoid profile settings.
     *
     * @param controlMode         the loop's control mode
     * @param setpoint            the loop's target
     * @param acceleration        the desired acceleration (unused by TalonFX onboard request)
     * @param pidSettings         the PID constants
     * @param feedForwardSettings the feedforward gains
     * @param updatePeriodically  whether to re-apply the loop settings every call
     */
    @Override
    public void pidSet(UnifiedControlMode controlMode, double setpoint, double acceleration, PIDSettings pidSettings,
                       FeedForwardSettings feedForwardSettings, boolean updatePeriodically) {
        pidSet(controlMode, setpoint, pidSettings, feedForwardSettings,
                TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS, updatePeriodically);
    }

    /**
     * Runs the requested control mode with default acceleration and empty trapezoid profile settings.
     *
     * @param controlMode         the loop's control mode
     * @param setpoint            the loop's target
     * @param pidSettings         the PID constants
     * @param feedForwardSettings the feedforward gains
     * @param updatePeriodically  whether to re-apply the loop settings every call
     */
    @Override
    public void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                       FeedForwardSettings feedForwardSettings, boolean updatePeriodically) {
        pidSet(controlMode, setpoint, DEFAULT_ACCELERATION, pidSettings, feedForwardSettings, updatePeriodically);
    }

    /**
     * Configures this talon to follow another {@link TalonFX}.
     *
     * @param master the leader {@link TalonFX}
     * @param invert {@code true} to oppose the leader's invert, {@code false} to align with it
     */
    public void follow(TalonFX master, boolean invert) {
        talonFX.setControl(new Follower(
                master.getDeviceID(),
                invert ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned
        ));
    }

    /**
     * Configures this talon to follow another {@link TalonFXWrapper}.
     *
     * @param master the leader {@link TalonFXWrapper}
     * @param invert {@code true} to oppose the leader's invert, {@code false} to align with it
     */
    public void follow(TalonFXWrapper master, boolean invert) {
        follow(master.talonFX, invert);
    }

    /**
     * Configures this talon to follow another {@link TalonFX} with aligned direction.
     *
     * @param master the leader {@link TalonFX}
     */
    public void follow(TalonFX master) {
        follow(master, false);
    }

    /**
     * Configures this talon to follow another {@link TalonFXWrapper} with aligned direction.
     *
     * @param master the leader {@link TalonFXWrapper}
     */
    public void follow(TalonFXWrapper master) {
        follow(master.talonFX);
    }

    /**
     * Sets the motor output as a duty cycle percentage.
     *
     * @param speed the desired output (-1.0 to 1.0)
     */
    @Override
    public void set(double speed) {
        talonFX.set(speed);
    }

    /**
     * Sets the motor output voltage.
     *
     * @param voltage the desired output voltage
     */
    @Override
    public void setVoltage(double voltage) {
        talonFX.setVoltage(voltage);
    }

    /**
     * Returns the current duty cycle output.
     *
     * @return the current output (-1.0 to 1.0)
     */
    @Override
    public double get() {
        return talonFX.get();
    }

    /**
     * Configures the motor output inversion direction.
     *
     * @param inverted {@code true} for clockwise-positive, {@code false} for counter-clockwise-positive
     */
    @Override
    public void setInverted(boolean inverted) {
        talonFX.getConfigurator().apply(motorOutputConfigs.withInverted(inverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive));
    }

    /**
     * Returns whether the motor output is configured as inverted (clockwise-positive).
     *
     * @return {@code true} if clockwise-positive, {@code false} otherwise
     */
    @Override
    public boolean getInverted() {
        return motorOutputConfigs.Inverted == InvertedValue.Clockwise_Positive;
    }

    /**
     * Disables the motor controller output.
     */
    @Override
    public void disable() {
        talonFX.disable();
    }

    /**
     * Stops the motor.
     */
    @Override
    public void stopMotor() {
        talonFX.stopMotor();
    }

    /**
     * Applies an encoder conversion factor by setting the inverse {@code SensorToMechanismRatio}.
     *
     * @param factor mechanism units per sensor rotation
     */
    public void setEncoderConversionFactor(double factor) {
        FeedbackConfigs configs = new FeedbackConfigs();
        configs.withSensorToMechanismRatio(UNIT_CONVERSION_NUMERATOR / factor);
        talonFX.getConfigurator().apply(configs);
    }

    /**
     * Returns the current integrated sensor position.
     *
     * @return sensor position
     */
    @Override
    public double getPosition() {
        return talonFX.getPosition().getValueAsDouble();
    }

    /**
     * Returns the current integrated sensor velocity.
     *
     * @return sensor velocity
     */
    @Override
    public double getVelocity() {
        return talonFX.getVelocity().getValueAsDouble();
    }

    /**
     * Returns the current integrated sensor acceleration.
     *
     * @return sensor acceleration
     */
    public double getAcceleration() {
        return talonFX.getAcceleration().getValueAsDouble();
    }

    /**
     * Returns the current torque current draw in amps.
     *
     * @return torque current (amps)
     */
    public double getCurrent() {
        return talonFX.getTorqueCurrent().getValueAsDouble();
    }

    /**
     * Returns the applied motor voltage.
     *
     * @return motor voltage (volts)
     */
    public double getVoltage() {
        return talonFX.getMotorVoltage().getValueAsDouble();
    }

    /**
     * Returns the underlying {@link TalonFX} device instance (including {@code getSimState()} for simulation).
     *
     * @return the wrapped {@link TalonFX}
     */
    public TalonFX getDevice() {
        return talonFX;
    }

    /**
     * Checks whether the measured value for {@code controlMode} is within {@code tolerance} of {@code setpoint}.
     *
     * @param controlMode the active control mode
     * @param tolerance   the maximum allowed error
     * @param setpoint    the target setpoint
     * @return {@code true} if within tolerance, {@code false} otherwise
     */
    @Override
    public boolean onTarget(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        double value = switch (controlMode) {
            case VELOCITY -> getVelocity();
            case POSITION, TRAPEZOID_PROFILE -> getPosition();
            case CURRENT -> getCurrent();
            case PERCENT_OUTPUT -> talonFX.get();
            case VOLTAGE -> getVoltage();
        };
        return Math.abs(value - setpoint) <= tolerance;
    }
}
