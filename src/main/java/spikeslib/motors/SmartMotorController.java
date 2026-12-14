package spikeslib.motors;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.UnifiedControlMode;
import spikeslib.motors.unified.UnifiedIdleMode;

public interface SmartMotorController extends MotorController {

    void resetMotorConfig();

    void setInverted(boolean inverted);

    boolean getInverted();

    void setIdleMode(UnifiedIdleMode idleMode);

    void setPIDSettings(PIDSettings pidSettings);

    void setFFSettings(FFSettings ffSettings);

    void setTrapezoidSettings(TrapezoidProfileSettings trapezoidProfileSettings);

    default void setClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings,
                                       TrapezoidProfileSettings profileSettings) {
        setPIDSettings(pidSettings);
        setFFSettings(ffSettings);
        setTrapezoidSettings(profileSettings);
    }

    default void setClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings) {
        setClosedLoopSettings(pidSettings, ffSettings, TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS);
    }

    void setEncoderPosition(double encoderPosition);

    void set(UnifiedControlMode controlMode, double setpoint);

    void stopMotor();

    double get(UnifiedControlMode controlMode);

    default boolean atSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return MathUtil.isNear(setpoint, get(controlMode), tolerance);
    }

    @Override
    default void set(double speed) {
        set(UnifiedControlMode.DUTY_CYCLE, speed);
    }

    @Override
    default void setVoltage(double outputVolts) {
        set(UnifiedControlMode.VOLTAGE, outputVolts);
    }

    @Override
    default double get() {
        return get(UnifiedControlMode.DUTY_CYCLE);
    }

    @Override
    default void disable() {
        stopMotor();
    }
}