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

    /**
     * Sets the encoder's position.
     */
    void setPosition(double position);

    default void resetPosition() {
        setPosition(0);
    }

    /**
     * Updates any control loops running on the drivetrain's motor controllers.
     *
     * @param controlMode              the loop's control mode
     * @param setpoint                 the loop's target
     * @param pidSettings              the PID constants
     * @param ffSettings      the feed forward gains
     * @param trapezoidProfileSettings the trapezoid profile settings
     * @param updatePeriodically       whether to update the loop's constants periodically
     */
    void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                FFSettings ffSettings, TrapezoidProfileSettings trapezoidProfileSettings,
                boolean updatePeriodically);

    /**
     * Updates any control loops running on the drivetrain's motor controllers.
     *
     * @param controlMode         the loop's control mode
     * @param setpoint            the loop's target
     * @param acceleration        the desired acceleration
     * @param pidSettings         the PID constants
     * @param ffSettings the feed forward gains
     * @param updatePeriodically  whether to update the loop's constants periodically
     */
    void pidSet(UnifiedControlMode controlMode, double setpoint, double acceleration, PIDSettings pidSettings,
                FFSettings ffSettings, boolean updatePeriodically);

    /**
     * Updates any control loops running on the drivetrain's motor controllers.
     *
     * @param controlMode         the loop's control mode
     * @param setpoint            the loop's target
     * @param pidSettings         the PID constants
     * @param ffSettings the feed forward gains
     * @param updatePeriodically  whether to update the loop's constants periodically
     */
    void pidSet(UnifiedControlMode controlMode, double setpoint, PIDSettings pidSettings,
                FFSettings ffSettings, boolean updatePeriodically);

    boolean onTarget(UnifiedControlMode controlMode, double tolerance, double setpoint);

    double getPosition();

    double getVelocity();
}
