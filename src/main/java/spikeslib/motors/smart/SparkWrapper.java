package spikeslib.motors.smart;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.*;
import spikeslib.control.FFController;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.unified.ClosedLoopControlMode;
import spikeslib.motors.smart.unified.OpenLoopControlMode;
import spikeslib.motors.smart.unified.UnifiedControlMode;
import spikeslib.motors.smart.unified.UnifiedIdleMode;

// TODO - fix the way the code applies the config (not persistent, and repeats)
public class SparkWrapper implements SmartMotorController {

    private FFController ffController;
    private final SparkMax sparkMax;
    private final SparkBaseConfigAccessor configAccessor;
    private SparkBaseConfig sparkConfig;
    private ClosedLoopConfig closedLoopConfig;
    private EncoderConfig encoderConfig;

    private PIDSettings lastPIDSettings;
    private TrapezoidProfileSettings lastTrapezoidSettings;

    public SparkWrapper(int deviceID) {
        sparkMax = new SparkMax(deviceID, SparkLowLevel.MotorType.kBrushless);
        sparkConfig = new SparkMaxConfig();
        configAccessor = sparkMax.configAccessor;
        ffController = new FFController(FFSettings.EMPTY_FF_SETTINGS);
        closedLoopConfig = new ClosedLoopConfig();
        encoderConfig = new EncoderConfig();
    }

    public SparkBaseConfig getSparkConfiguration() {
        return sparkConfig;
    }

    public void applyConfiguration(SparkBaseConfig newConfig) {
        sparkConfig.apply(newConfig);
        sparkMax.configure(sparkConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void applyClosedLoopConfig(ClosedLoopConfig newConfig) {
        closedLoopConfig.apply(newConfig);
        sparkMax.configure(sparkConfig.apply(closedLoopConfig),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void restoreFactoryDefaults() {
        lastPIDSettings = null;
        lastTrapezoidSettings = null;
        sparkConfig = new SparkMaxConfig();
        closedLoopConfig = new ClosedLoopConfig();
        encoderConfig = new EncoderConfig();
        ffController = new FFController(FFSettings.EMPTY_FF_SETTINGS);
        sparkConfig.idleMode(UnifiedIdleMode.COAST.getSparkIdleMode());
        sparkMax.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void setInverted(boolean inverted) {
        sparkConfig.inverted(inverted);
        sparkMax.configure(sparkConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public boolean getInverted() {
        return configAccessor.getInverted();
    }

    @Override
    public void stop() {
        sparkMax.stopMotor();
    }

    public void follow(SparkWrapper master, boolean opposeLeader) {
        sparkMax.configure(sparkConfig.follow(master.sparkMax, opposeLeader),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void unfollow() {
        sparkConfig.disableFollowerMode();
        sparkMax.configure(sparkConfig, ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
    }

    @Override
    public void setIdleMode(UnifiedIdleMode idleMode) {
        sparkConfig.idleMode(idleMode.getSparkIdleMode());
        sparkMax.configure(sparkConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void configurePID(PIDSettings settings) {
        if (!hasPIDChanged(settings)) return;
        closedLoopConfig.pid(settings.kP(), settings.kI(), settings.kD());
        closedLoopConfig.iZone(settings.iZone());
        sparkMax.configure(sparkConfig.apply(closedLoopConfig),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        lastPIDSettings = settings;
    }

    @Override
    public void configureFF(FFSettings settings) {
        ffController = new FFController(settings);
    }

    @Override
    public void configureTrapezoid(TrapezoidProfileSettings settings) {
        if (!hasTrapezoidChanged(settings)) return;
        closedLoopConfig.maxMotion.cruiseVelocity(
                settings.maxVelocity()).maxAcceleration(settings.maxAcceleration());
        sparkMax.configure(sparkConfig.apply(closedLoopConfig),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        lastTrapezoidSettings = settings;
    }

    private boolean hasPIDChanged(PIDSettings settings) {
        return !settings.equals(lastPIDSettings);
    }

    private boolean hasTrapezoidChanged(TrapezoidProfileSettings settings) {
        return !settings.equals(lastTrapezoidSettings);
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        sparkMax.getEncoder().setPosition(encoderPosition);
    }

    public void set(UnifiedControlMode controlMode, double setpoint, double acceleration) {
        double ff = controlMode instanceof OpenLoopControlMode ? 0 : calculateFF(setpoint, acceleration);
        sparkMax.getClosedLoopController().setSetpoint(setpoint, controlMode.toSparkControlType(),
                ClosedLoopSlot.kSlot0, ff);
    }

    protected double calculateFF(double setpoint, double acceleration) {
        double source = switch (ffController.getControlMode()) {
            case LINEAR_POSITION, ANGULAR_POSITION -> get(ClosedLoopControlMode.POSITION);
            case LINEAR_VELOCITY, ANGULAR_VELOCITY -> get(ClosedLoopControlMode.VELOCITY);
        };
        return ffController.calculate(source, setpoint, acceleration);
    }

    @Override
    public void set(UnifiedControlMode controlMode, double setpoint) {
        set(controlMode, setpoint, 0);
    }

    public void setPositionConversionFactor(double factor) {
        encoderConfig.positionConversionFactor(factor);
        sparkMax.configure(sparkConfig.apply(encoderConfig), ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
    }

    public void setVelocityConversionFactor(double factor) {
        encoderConfig.velocityConversionFactor(factor);
        sparkMax.configure(sparkConfig.apply(encoderConfig), ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
    }

    @Override
    public double get(UnifiedControlMode controlMode) {
        if (controlMode instanceof OpenLoopControlMode openMode) {
            return switch (openMode) {
                case CURRENT -> sparkMax.getOutputCurrent();
                case DUTY_CYCLE -> sparkMax.getAppliedOutput();
                case VOLTAGE -> sparkMax.getAppliedOutput() * sparkMax.getBusVoltage();
            };
        } else {
            return switch ((ClosedLoopControlMode) controlMode) {
                case TRAPEZOID_PROFILE, POSITION -> sparkMax.getEncoder().getPosition();
                case VELOCITY -> sparkMax.getEncoder().getVelocity();
            };
        }
    }

    public SparkBase getDevice() {
        return sparkMax;
    }
}
