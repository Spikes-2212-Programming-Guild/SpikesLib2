package spikeslib.motors.smart;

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
import spikeslib.motors.smart.unified.ClosedLoopControlMode;
import spikeslib.motors.smart.unified.OpenLoopControlMode;
import spikeslib.motors.smart.unified.UnifiedControlMode;
import spikeslib.motors.smart.unified.UnifiedIdleMode;

public class TalonFXWrapper implements SmartMotorController {

    protected final TalonFX talonFX;
    protected Slot0Configs closedLoopConfig;
    protected MotionMagicConfigs profileConfig;
    protected MotorOutputConfigs motorOutputConfigs;

    public TalonFXWrapper(int deviceId, CANBus canbus) {
        talonFX = new TalonFX(deviceId, canbus);
        restoreFactoryDefaults();
    }

    @Override
    public void restoreFactoryDefaults() {
        closedLoopConfig = new Slot0Configs();
        motorOutputConfigs = new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);
        profileConfig = new MotionMagicConfigs();
        talonFX.getConfigurator().apply(new TalonFXConfiguration());
        setIdleMode(UnifiedIdleMode.COAST);
    }

    @Override
    public void setInverted(boolean inverted) {
        motorOutputConfigs.Inverted = inverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        talonFX.getConfigurator().apply(motorOutputConfigs);
    }

    @Override
    public boolean getInverted() {
        return motorOutputConfigs.Inverted == InvertedValue.Clockwise_Positive;
    }

    @Override
    public void setIdleMode(UnifiedIdleMode idleMode) {
        talonFX.getConfigurator().apply(motorOutputConfigs.withNeutralMode(idleMode.getTalonFXIdleMode()));
    }

    @Override
    public void configurePID(PIDSettings pidSettings) {
        if (!hasPIDChanged(pidSettings)) {
            return;
        }
        closedLoopConfig.kP = pidSettings.kP();
        closedLoopConfig.kI = pidSettings.kI();
        closedLoopConfig.kD = pidSettings.kD();
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    private boolean hasPIDChanged(PIDSettings settings) {
        return closedLoopConfig.kP != settings.kP()
                || closedLoopConfig.kI != settings.kI()
                || closedLoopConfig.kD != settings.kD();
    }

    private boolean hasTrapezoidChanged(TrapezoidProfileSettings settings) {
        return profileConfig.MotionMagicAcceleration != settings.maxAcceleration()
                || profileConfig.MotionMagicCruiseVelocity != settings.maxVelocity()
                || profileConfig.MotionMagicJerk != settings.curve();
    }

    private boolean hasFFChanged(FFSettings ffSettings, GravityTypeValue kGType, StaticFeedforwardSignValue kSType) {
        return closedLoopConfig.kS != ffSettings.kS() || closedLoopConfig.kV != ffSettings.kV()
                || closedLoopConfig.kA != ffSettings.kA() || closedLoopConfig.kG != ffSettings.kG()
                || closedLoopConfig.GravityType != kGType || closedLoopConfig.StaticFeedforwardSign != kSType;
    }

    @Override
    public void configureFF(FFSettings ffSettings) {
        GravityTypeValue kGType = switch (ffSettings.controlMode()) {
            case LINEAR_POSITION, LINEAR_VELOCITY -> GravityTypeValue.Elevator_Static;
            case ANGULAR_POSITION, ANGULAR_VELOCITY -> GravityTypeValue.Arm_Cosine;
        };
        StaticFeedforwardSignValue kSType = switch (ffSettings.controlMode()) {
            case LINEAR_POSITION, ANGULAR_POSITION -> StaticFeedforwardSignValue.UseClosedLoopSign;
            case LINEAR_VELOCITY, ANGULAR_VELOCITY -> StaticFeedforwardSignValue.UseVelocitySign;
        };
        if (!hasFFChanged(ffSettings, kGType, kSType)) return;
        closedLoopConfig.kS = ffSettings.kS();
        closedLoopConfig.kV = ffSettings.kV();
        closedLoopConfig.kA = ffSettings.kA();
        closedLoopConfig.kG = ffSettings.kG();
        closedLoopConfig.GravityType = kGType;
        closedLoopConfig.StaticFeedforwardSign = kSType;
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    @Override
    public void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings) {
        if (!hasTrapezoidChanged(trapezoidProfileSettings)) {
            return;
        }
        profileConfig.MotionMagicAcceleration = trapezoidProfileSettings.maxAcceleration();
        profileConfig.MotionMagicCruiseVelocity = trapezoidProfileSettings.maxVelocity();
        profileConfig.MotionMagicJerk = trapezoidProfileSettings.curve();
        talonFX.getConfigurator().apply(profileConfig);
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        talonFX.setPosition(encoderPosition);
    }

    public void setEncoderConversionFactor(double factor) {
        FeedbackConfigs configs = new FeedbackConfigs();
        configs.withSensorToMechanismRatio(1 / factor);
        talonFX.getConfigurator().apply(configs);
    }

    @Override
    public void set(UnifiedControlMode controlMode, double setpoint) {
        talonFX.setControl(controlMode.toTalonFXRequest(setpoint));
    }

    public void follow(TalonFXWrapper master, boolean opposeLeader) {
        talonFX.setControl(new Follower(master.getDevice().getDeviceID(),
                opposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    }

    public void follow(TalonFXWrapper master) {
        follow(master, true);
    }

    @Override
    public void stop() {
        talonFX.stopMotor();
    }

    @Override
    public double get(UnifiedControlMode controlMode) {
        if (controlMode instanceof OpenLoopControlMode openMode) {
            return switch (openMode) {
                case CURRENT -> talonFX.getTorqueCurrent().getValueAsDouble();
                case DUTY_CYCLE -> talonFX.get();
                case VOLTAGE -> talonFX.getMotorVoltage().getValueAsDouble();
            };
        } else {
            return switch ((ClosedLoopControlMode) controlMode) {
                case TRAPEZOID_PROFILE, POSITION -> talonFX.getPosition().getValueAsDouble();
                case VELOCITY -> talonFX.getVelocity().getValueAsDouble();
            };
        }
    }

    public double getAcceleration() {
        return talonFX.getAcceleration().getValueAsDouble();
    }

    public TalonFX getDevice() {
        return talonFX;
    }

    public TalonFXConfigurator getConfigurator() {
        return talonFX.getConfigurator();
    }
}