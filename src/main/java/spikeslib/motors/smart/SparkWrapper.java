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

// TODO - fix the way the code applies the config (not persistent, and repeats)
public class SparkWrapper implements SmartMotorController {

    private FFController ffController;
    private final SparkMax sparkMax;
    private final SparkBaseConfigAccessor configAccessor;
    private SparkBaseConfig sparkConfig;
    private ClosedLoopConfig closedLoopConfig;
    private EncoderConfig encoderConfig;

    private PIDSettings lastPIDSettings = PIDSettings.EMPTY_PID_SETTINGS();

    public SparkWrapper(int deviceID) {
        sparkMax = new SparkMax(deviceID, SparkLowLevel.MotorType.kBrushless);
        sparkConfig = new SparkMaxConfig();
        configAccessor = sparkMax.configAccessor;
        ffController = new FFController(FFSettings.EMPTY_FF_SETTINGS());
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

    public ClosedLoopConfig getClosedLoopConfiguration() {
        return closedLoopConfig;
    }

    public void applyClosedLoopConfig(ClosedLoopConfig newConfig) {
        closedLoopConfig.apply(newConfig);
        sparkMax.configure(sparkConfig.apply(closedLoopConfig),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void restoreFactoryDefaults() {
        sparkConfig = new SparkMaxConfig();
        closedLoopConfig = new ClosedLoopConfig();
        encoderConfig = new EncoderConfig();
        ffController = new FFController(FFSettings.EMPTY_FF_SETTINGS());
        lastPIDSettings = PIDSettings.EMPTY_PID_SETTINGS();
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
    public void configurePID(PIDSettings pidSettings) {
        if (pidSettings.equals(lastPIDSettings)) return;
        lastPIDSettings = new PIDSettings(pidSettings);

        closedLoopConfig.pid(pidSettings.getkP(), pidSettings.getkI(), pidSettings.getkD());
        closedLoopConfig.iZone(pidSettings.getIZone());
        sparkMax.configure(sparkConfig.apply(closedLoopConfig), ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
    }

    @Override
    public void configureFF(FFSettings ffSettings) {
        ffController = new FFController(ffSettings);
    }

    @Override
    public void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings) {
        closedLoopConfig.maxMotion
                .cruiseVelocity(trapezoidProfileSettings.getMaxVelocity())
                .maxAcceleration(trapezoidProfileSettings.getMaxAcceleration());
        sparkMax.configure(sparkConfig.apply(closedLoopConfig),
                ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        sparkMax.getEncoder().setPosition(encoderPosition);
    }

    public void set(UnifiedControlMode controlMode, double setpoint, double acceleration) {
        boolean useFF = switch (controlMode) {
            case CURRENT, VOLTAGE, DUTY_CYCLE -> false;
            case POSITION, VELOCITY, TRAPEZOID_PROFILE -> true;
        };
        if (useFF) {
            double source = switch (ffController.getControlMode()) {
                case LINEAR_POSITION, ANGULAR_POSITION -> get(UnifiedControlMode.POSITION);
                case LINEAR_VELOCITY, ANGULAR_VELOCITY -> get(UnifiedControlMode.VELOCITY);
            };
            double ff = ffController.calculate(source, setpoint, acceleration);
            sparkMax.getClosedLoopController().setSetpoint(setpoint, controlMode.getSparkControlType(),
                    ClosedLoopSlot.kSlot0, ff);
        } else {
            sparkMax.getClosedLoopController().setSetpoint(setpoint, controlMode.getSparkControlType(),
                    ClosedLoopSlot.kSlot0);
        }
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
        return switch (controlMode) {
            case VELOCITY -> sparkMax.getEncoder().getVelocity();
            case POSITION, TRAPEZOID_PROFILE -> sparkMax.getEncoder().getPosition();
            case CURRENT -> sparkMax.getOutputCurrent();
            case DUTY_CYCLE -> sparkMax.getAppliedOutput();
            case VOLTAGE -> sparkMax.getAppliedOutput() * sparkMax.getBusVoltage();
        };
    }

    public SparkBase getDevice() {
        return sparkMax;
    }
}
