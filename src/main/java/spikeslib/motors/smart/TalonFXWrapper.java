package spikeslib.motors.smart;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;

public class TalonFXWrapper implements SmartMotorController {

    protected final TalonFX talonFX;
    protected Slot0Configs closedLoopConfig;
    protected MotorOutputConfigs motorOutputConfigs;

    public TalonFXWrapper(int deviceId, CANBus canbus) {
        talonFX = new TalonFX(deviceId, canbus);
        restoreFactoryDefaults();
    }

    @Override
    public void restoreFactoryDefaults() {
        closedLoopConfig = new Slot0Configs();
        motorOutputConfigs = new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);
        talonFX.getConfigurator().apply(new TalonFXConfiguration());
        setIdleMode(UnifiedIdleMode.COAST);
    }

    @Override
    public void setInverted(boolean inverted) {
        talonFX.getConfigurator().apply(motorOutputConfigs.withInverted(inverted ?
                InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive));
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
        if (closedLoopConfig.kP == pidSettings.getkP()
                && closedLoopConfig.kI == pidSettings.getkI()
                && closedLoopConfig.kD == pidSettings.getkD()) {
            return;
        }
        closedLoopConfig.kP = pidSettings.getkP();
        closedLoopConfig.kI = pidSettings.getkI();
        closedLoopConfig.kD = pidSettings.getkD();
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    @Override
    public void configureFF(FFSettings ffSettings) {
        GravityTypeValue kGType = switch (ffSettings.getControlMode()) {
            case LINEAR_POSITION, LINEAR_VELOCITY -> GravityTypeValue.Elevator_Static;
            case ANGULAR_POSITION, ANGULAR_VELOCITY -> GravityTypeValue.Arm_Cosine;
        };
        StaticFeedforwardSignValue kSType = switch (ffSettings.getControlMode()) {
            case LINEAR_POSITION, ANGULAR_POSITION -> StaticFeedforwardSignValue.UseClosedLoopSign;
            case LINEAR_VELOCITY, ANGULAR_VELOCITY -> StaticFeedforwardSignValue.UseVelocitySign;
        };
        if (closedLoopConfig.kS == ffSettings.getkS() && closedLoopConfig.kV == ffSettings.getkV()
                && closedLoopConfig.kA == ffSettings.getkA() && closedLoopConfig.kG == ffSettings.getkG()
                && closedLoopConfig.GravityType == kGType && closedLoopConfig.StaticFeedforwardSign == kSType) return;

        closedLoopConfig.kS = ffSettings.getkS();
        closedLoopConfig.kV = ffSettings.getkV();
        closedLoopConfig.kA = ffSettings.getkA();
        closedLoopConfig.kG = ffSettings.getkG();
        closedLoopConfig.GravityType = kGType;
        closedLoopConfig.StaticFeedforwardSign = kSType;
        talonFX.getConfigurator().apply(closedLoopConfig);
    }

    @Override
    public void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings) {
        MotionMagicConfigs config = new MotionMagicConfigs();
        config.MotionMagicAcceleration = trapezoidProfileSettings.getMaxAcceleration();
        config.MotionMagicCruiseVelocity = trapezoidProfileSettings.getMaxVelocity();
        config.MotionMagicJerk = trapezoidProfileSettings.getCurve();
        talonFX.getConfigurator().apply(config);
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
        ControlRequest request = switch (controlMode) {
            case CURRENT -> new TorqueCurrentFOC(setpoint);
            case DUTY_CYCLE -> new DutyCycleOut(setpoint);
            case TRAPEZOID_PROFILE -> new MotionMagicDutyCycle(setpoint);
            case VOLTAGE -> new VoltageOut(setpoint);
            case VELOCITY -> new VelocityDutyCycle(setpoint);
            case POSITION -> new PositionDutyCycle(setpoint);
        };
        talonFX.setControl(request);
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
        return switch (controlMode) {
            case VELOCITY -> talonFX.getVelocity().getValueAsDouble();
            case POSITION, TRAPEZOID_PROFILE -> talonFX.getPosition().getValueAsDouble();
            case CURRENT -> talonFX.getTorqueCurrent().getValueAsDouble();
            case DUTY_CYCLE -> talonFX.get();
            case VOLTAGE -> talonFX.getMotorVoltage().getValueAsDouble();
        };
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