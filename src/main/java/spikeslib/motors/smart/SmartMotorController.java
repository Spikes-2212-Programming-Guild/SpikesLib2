package spikeslib.motors.smart;

import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;

/**
 * A {@link MotorController} that can run control loops.
 *
 * @author Camellia Lami
 */
public interface SmartMotorController extends MotorController {

    void configurePID(PIDSettings pidSettings);

    void configureFF(FFSettings ffSettings);

    void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings);

    default void configureLoop(PIDSettings pidSettings, FFSettings ffSettings,
                               TrapezoidProfileSettings trapezoidProfileSettings) {
        configurePID(pidSettings);
        configureFF(ffSettings);
        configureTrapezoid(trapezoidProfileSettings);
    }

    void setEncoderPosition(double position);

    default void resetEncoderPosition() {
        setEncoderPosition(0);
    }

    void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                FFSettings ffSettings, TrapezoidProfileSettings trapezoidProfileSettings,
                boolean updatePeriodically);

    void pidSet(UnifiedControlMode controlMode, double setpoint, double acceleration, PIDSettings pidSettings,
                FFSettings ffSettings, boolean updatePeriodically);

    void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                FFSettings ffSettings, boolean updatePeriodically);

    boolean onTarget(UnifiedControlMode controlMode, double tolerance, double setpoint);

    double getPosition();

    double getVelocity();
}
