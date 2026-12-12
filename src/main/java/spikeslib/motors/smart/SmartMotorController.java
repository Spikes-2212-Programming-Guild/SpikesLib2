package spikeslib.motors.smart;

import edu.wpi.first.math.MathUtil;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;

public interface SmartMotorController {

    void restoreFactoryDefaults();

    void setInverted(boolean inverted);

    boolean getInverted();

    void setIdleMode(UnifiedIdleMode idleMode);

    void configurePID(PIDSettings pidSettings);

    void configureFF(FFSettings ffSettings);

    void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings);

    default void configureClosedLoop(PIDSettings pidSettings, FFSettings ffSettings,
                                     TrapezoidProfileSettings trapezoidProfileSettings) {
        configurePID(pidSettings);
        configureFF(ffSettings);
        configureTrapezoid(trapezoidProfileSettings);
    }

    void setEncoderPosition(double encoderPosition);

    void set(UnifiedControlMode controlMode, double setpoint);

    void stop();

    double get(UnifiedControlMode controlMode);

    default boolean onSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return MathUtil.isNear(setpoint, get(controlMode), tolerance);
    }
}