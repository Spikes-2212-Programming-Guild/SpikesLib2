package spikeslib.motors;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.ControlType;
import spikeslib.motors.unified.SetpointType;
import spikeslib.motors.unified.UnifiedIdleMode;

import java.util.function.Consumer;
import java.util.function.Function;

/**
 * This class provides four ways to manage motor configuration:
 *
 * <li>{@code changeSettings} – Uses a {@link Consumer} to modify and apply specific
 * configuration settings (e.g. {@code VoltageConfigs}).</li>
 * <li>{@code getFromSettings} – Uses a {@link Function} to retrieve values from
 * specific configuration settings (e.g. {@code CurrentLimitsConfigs}).</li>
 * <li>{@code resetMotorConfig} – Restores all motor configurations to their defaults.</li>
 * <li>Utility methods – Provides convenient methods for common configuration
 * changes and value retrieval (e.g. {@code setInverted}, {@code getInverted}).</li>
 */
// TODO - add proper status code handling
public class TalonFXWrapper implements SmartMotorController {

    protected final TalonFX talonFX;
    private final Slot0Configs closedLoopConfig = new Slot0Configs();
    private final MotionMagicConfigs motionMagicConfigs = new MotionMagicConfigs();
    private final MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs();
    private final FeedbackConfigs feedbackConfigs = new FeedbackConfigs();
    private final CurrentLimitsConfigs currentLimitsConfig = new CurrentLimitsConfigs();
    private final VoltageConfigs voltageConfigs = new VoltageConfigs();
    private final TorqueCurrentConfigs torqueCurrentConfigs = new TorqueCurrentConfigs();
    private final OpenLoopRampsConfigs openLoopRampsConfigs = new OpenLoopRampsConfigs();
    private final ClosedLoopRampsConfigs closedLoopRampsConfigs = new ClosedLoopRampsConfigs();
    private final SoftwareLimitSwitchConfigs softwareLimitSwitchConfigs = new SoftwareLimitSwitchConfigs();
    private final HardwareLimitSwitchConfigs hardwareLimitSwitchConfigs = new HardwareLimitSwitchConfigs();
    private final ClosedLoopGeneralConfigs closedLoopGeneralConfigs = new ClosedLoopGeneralConfigs();

    public TalonFXWrapper(int deviceId, CANBus canbus) {
        talonFX = new TalonFX(deviceId, canbus);
        resetMotorConfig();
    }

    @Override
    public void resetMotorConfig() {
        talonFX.getConfigurator().apply(new TalonFXConfiguration());
        talonFX.getConfigurator().refresh(closedLoopConfig);
        talonFX.getConfigurator().refresh(motionMagicConfigs);
        talonFX.getConfigurator().refresh(motorOutputConfigs);
        talonFX.getConfigurator().refresh(feedbackConfigs);
        talonFX.getConfigurator().refresh(currentLimitsConfig);
        talonFX.getConfigurator().refresh(voltageConfigs);
        talonFX.getConfigurator().refresh(torqueCurrentConfigs);
        talonFX.getConfigurator().refresh(openLoopRampsConfigs);
        talonFX.getConfigurator().refresh(closedLoopRampsConfigs);
        talonFX.getConfigurator().refresh(softwareLimitSwitchConfigs);
        talonFX.getConfigurator().refresh(hardwareLimitSwitchConfigs);
        talonFX.getConfigurator().refresh(closedLoopGeneralConfigs);
    }

    @Override
    public void setInverted(boolean inverted) {
        var invertedValue = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        changeMotorOutputConfig(c -> c.withInverted(invertedValue));
    }

    @Override
    public boolean getInverted() {
        return getFromMotorOutputConfig(c -> c.Inverted == InvertedValue.Clockwise_Positive);
    }

    @Override
    public void setIdleMode(UnifiedIdleMode idleMode) {
        changeMotorOutputConfig(c -> c.withNeutralMode(idleMode.getTalonFXIdleMode()));
    }

    @Override
    public void setPIDSettings(PIDSettings pidSettings) {
        if (!hasPIDChanged(pidSettings)) {
            return;
        }
        changeClosedLoopConfig(c -> c.withKP(pidSettings.kP())
                .withKI(pidSettings.kI()).withKD(pidSettings.kD()));
    }

    private boolean hasPIDChanged(PIDSettings settings) {
        return closedLoopConfig.kP != settings.kP()
                || closedLoopConfig.kI != settings.kI()
                || closedLoopConfig.kD != settings.kD();
    }

    @Override
    public void setFFSettings(FFSettings ffSettings) {
        GravityTypeValue kGType = switch (ffSettings.controlMode()) {
            case LINEAR_POSITION, LINEAR_VELOCITY -> GravityTypeValue.Elevator_Static;
            case ANGULAR_POSITION, ANGULAR_VELOCITY -> GravityTypeValue.Arm_Cosine;
        };
        StaticFeedforwardSignValue kSType = switch (ffSettings.controlMode()) {
            case LINEAR_POSITION, ANGULAR_POSITION -> StaticFeedforwardSignValue.UseClosedLoopSign;
            case LINEAR_VELOCITY, ANGULAR_VELOCITY -> StaticFeedforwardSignValue.UseVelocitySign;
        };
        if (!hasFFChanged(ffSettings, kGType, kSType)) return;
        changeClosedLoopConfig(c -> c
                .withKS(ffSettings.kS())
                .withKV(ffSettings.kV())
                .withKA(ffSettings.kA())
                .withKG(ffSettings.kG())
                .withGravityType(kGType)
                .withStaticFeedforwardSign(kSType)
        );
    }

    private boolean hasFFChanged(FFSettings ffSettings, GravityTypeValue kGType, StaticFeedforwardSignValue kSType) {
        return closedLoopConfig.kS != ffSettings.kS() || closedLoopConfig.kV != ffSettings.kV()
                || closedLoopConfig.kA != ffSettings.kA() || closedLoopConfig.kG != ffSettings.kG()
                || closedLoopConfig.GravityType != kGType || closedLoopConfig.StaticFeedforwardSign != kSType;
    }

    @Override
    public void setTrapezoidSettings(TrapezoidProfileSettings profileSettings) {
        if (!hasTrapezoidChanged(profileSettings)) {
            return;
        }
        changeMotionMagicConfig(c -> c
                .withMotionMagicAcceleration(profileSettings.maxAcceleration())
                .withMotionMagicCruiseVelocity(profileSettings.maxVelocity())
                .withMotionMagicJerk(profileSettings.curve()));
    }

    private boolean hasTrapezoidChanged(TrapezoidProfileSettings settings) {
        return motionMagicConfigs.MotionMagicAcceleration != settings.maxAcceleration()
                || motionMagicConfigs.MotionMagicCruiseVelocity != settings.maxVelocity()
                || motionMagicConfigs.MotionMagicJerk != settings.curve();
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        talonFX.setPosition(encoderPosition);
    }

    public void setEncoderConversionFactor(double factor) {
        changeFeedbackConfig(c -> c.withSensorToMechanismRatio(1 / factor));
    }

    @Override
    public void set(SetpointType setpointType, double setpoint) {
        talonFX.setControl(setpointType.toTalonFXRequest(setpoint));
    }

    @Override
    public void set(ControlType controlType, double setpoint) {
        talonFX.setControl(controlType.toTalonFXRequest(setpoint));
    }

    public void follow(TalonFXWrapper master, boolean opposeLeader) {
        talonFX.setControl(new Follower(master.getDevice().getDeviceID(),
                opposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    }

    public void follow(TalonFXWrapper master) {
        follow(master, true);
    }

    @Override
    public void stopMotor() {
        talonFX.stopMotor();
    }

    @Override
    public double get(ControlType controlMode) {
        return switch (controlMode) {
            case DUTY_CYCLE -> talonFX.get();
            case VOLTAGE -> talonFX.getMotorVoltage().getValueAsDouble();
        };
    }

    @Override
    public double get(SetpointType setpointType) {
        return switch (setpointType) {
            case CURRENT -> talonFX.getTorqueCurrent().getValueAsDouble();
            case TRAPEZOID_PROFILE, POSITION -> talonFX.getPosition().getValueAsDouble();
            case VELOCITY -> talonFX.getVelocity().getValueAsDouble();
        };
    }

    public double getAcceleration() {
        return talonFX.getAcceleration().getValueAsDouble();
    }

    public void setSupplyCurrentLimit(double amps) {
        changeCurrentLimitsConfig(c -> c
                .withSupplyCurrentLimit(amps)
                .withSupplyCurrentLimitEnable(true));
    }

    public void setStatorCurrentLimit(double amps) {
        changeCurrentLimitsConfig(c -> c
                .withStatorCurrentLimit(amps)
                .withStatorCurrentLimitEnable(true));
    }

    public void disableSupplyCurrentLimit() {
        changeCurrentLimitsConfig(c -> c.withSupplyCurrentLimitEnable(false));
    }

    public void disableStatorCurrentLimit() {
        changeCurrentLimitsConfig(c -> c.withStatorCurrentLimitEnable(false));
    }

    public TalonFX getDevice() {
        return talonFX;
    }

    public void changeClosedLoopConfig(Consumer<Slot0Configs> configurator) {
        configurator.accept(closedLoopConfig);
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    public void changeMotionMagicConfig(Consumer<MotionMagicConfigs> configurator) {
        configurator.accept(motionMagicConfigs);
        talonFX.getConfigurator().apply(motionMagicConfigs);
    }

    public void changeMotorOutputConfig(Consumer<MotorOutputConfigs> configurator) {
        configurator.accept(motorOutputConfigs);
        talonFX.getConfigurator().apply(motorOutputConfigs);
    }

    public void changeFeedbackConfig(Consumer<FeedbackConfigs> configurator) {
        configurator.accept(feedbackConfigs);
        talonFX.getConfigurator().apply(feedbackConfigs);
    }

    public void changeCurrentLimitsConfig(Consumer<CurrentLimitsConfigs> configurator) {
        configurator.accept(currentLimitsConfig);
        talonFX.getConfigurator().apply(currentLimitsConfig);
    }

    public void changeVoltageConfig(Consumer<VoltageConfigs> configurator) {
        configurator.accept(voltageConfigs);
        talonFX.getConfigurator().apply(voltageConfigs);
    }

    public void changeTorqueCurrentConfig(Consumer<TorqueCurrentConfigs> configurator) {
        configurator.accept(torqueCurrentConfigs);
        talonFX.getConfigurator().apply(torqueCurrentConfigs);
    }

    public void changeOpenLoopRampsConfig(Consumer<OpenLoopRampsConfigs> configurator) {
        configurator.accept(openLoopRampsConfigs);
        talonFX.getConfigurator().apply(openLoopRampsConfigs);
    }

    public void changeClosedLoopRampsConfig(Consumer<ClosedLoopRampsConfigs> configurator) {
        configurator.accept(closedLoopRampsConfigs);
        talonFX.getConfigurator().apply(closedLoopRampsConfigs);
    }

    public void changeSoftwareLimitSwitchConfig(Consumer<SoftwareLimitSwitchConfigs> configurator) {
        configurator.accept(softwareLimitSwitchConfigs);
        talonFX.getConfigurator().apply(softwareLimitSwitchConfigs);
    }

    public void changeHardwareLimitSwitchConfig(Consumer<HardwareLimitSwitchConfigs> configurator) {
        configurator.accept(hardwareLimitSwitchConfigs);
        talonFX.getConfigurator().apply(hardwareLimitSwitchConfigs);
    }

    public void changeClosedLoopGeneralConfig(Consumer<ClosedLoopGeneralConfigs> configurator) {
        configurator.accept(closedLoopGeneralConfigs);
        talonFX.getConfigurator().apply(closedLoopGeneralConfigs);
    }

    public <T> T getFromClosedLoopConfig(Function<Slot0Configs, T> getter) {
        return getter.apply(closedLoopConfig.clone());
    }

    public <T> T getFromMotionMagicConfig(Function<MotionMagicConfigs, T> getter) {
        return getter.apply(motionMagicConfigs.clone());
    }

    public <T> T getFromMotorOutputConfig(Function<MotorOutputConfigs, T> getter) {
        return getter.apply(motorOutputConfigs.clone());
    }

    public <T> T getFromFeedbackConfig(Function<FeedbackConfigs, T> getter) {
        return getter.apply(feedbackConfigs);
    }

    public <T> T getFromCurrentLimitsConfig(Function<CurrentLimitsConfigs, T> getter) {
        return getter.apply(currentLimitsConfig.clone());
    }

    public <T> T getFromVoltageConfig(Function<VoltageConfigs, T> getter) {
        return getter.apply(voltageConfigs.clone());
    }

    public <T> T getFromTorqueCurrentConfig(Function<TorqueCurrentConfigs, T> getter) {
        return getter.apply(torqueCurrentConfigs.clone());
    }

    public <T> T getFromOpenLoopRampsConfig(Function<OpenLoopRampsConfigs, T> getter) {
        return getter.apply(openLoopRampsConfigs.clone());
    }

    public <T> T getFromClosedLoopRampsConfig(Function<ClosedLoopRampsConfigs, T> getter) {
        return getter.apply(closedLoopRampsConfigs.clone());
    }

    public <T> T getFromSoftwareLimitSwitchConfig(Function<SoftwareLimitSwitchConfigs, T> getter) {
        return getter.apply(softwareLimitSwitchConfigs.clone());
    }

    public <T> T getFromHardwareLimitSwitchConfig(Function<HardwareLimitSwitchConfigs, T> getter) {
        return getter.apply(hardwareLimitSwitchConfigs.clone());
    }

    public <T> T getFromConfig(Function<ClosedLoopGeneralConfigs, T> getter) {
        return getter.apply(closedLoopGeneralConfigs.clone());
    }
}