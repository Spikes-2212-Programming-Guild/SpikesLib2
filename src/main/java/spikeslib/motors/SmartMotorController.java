package spikeslib.motors;

import edu.wpi.first.math.MathUtil;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.ControlType;
import spikeslib.motors.unified.SetpointType;
import spikeslib.motors.unified.UnifiedIdleMode;

public interface SmartMotorController {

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

    // TODO - consider renaming the two "set" and "get" methods differently
    void set(SetpointType controlMode, double setpoint);

    void set(ControlType controlMode, double setpoint);

    void stopMotor();

    double get(ControlType controlMode);

    double get(SetpointType controlMode);

    default boolean atSetpoint(SetpointType controlMode, double tolerance, double setpoint) {
        return MathUtil.isNear(setpoint, get(controlMode), tolerance);
    }
}
