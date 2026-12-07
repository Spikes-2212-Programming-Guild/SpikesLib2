package spikeslib.commandbased.tank.commands.smartmotorcontrollerdrivetrain;

import spikeslib.commandbased.tank.smartmotorcontrollerdrivetrain.SmartMotorControllerTankDrivetrain;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.UnifiedControlMode;

import java.util.function.Supplier;

/**
 * A command that moves a {@link SmartMotorControllerTankDrivetrain} by running a trapezoid profile control loop on its
 * master motor controllers.
 *
 * @author Yoel Perman Brilliant
 * @see SmartMotorControllerTankDrivetrain
 * @see MoveSmartMotorControllerTankDrivetrain
 */
public class MoveSmartMotorControllerTankDrivetrainTrapezically extends MoveSmartMotorControllerTankDrivetrain {

    /**
     * The loops' trapezoid profile configurations.
     */
    protected final TrapezoidProfileSettings trapezoidProfileSettings;

    /**
     * Constructs a new instance of {@link MoveSmartMotorControllerTankDrivetrainTrapezically}.
     *
     * @param drivetrain               the {@link SmartMotorControllerTankDrivetrain} this command will run on
     * @param leftPIDSettings          the left side's loop's PID constants
     * @param rightPIDSettings         the right side's loop's PID constants
     * @param ffSettings      the loop's feed forward gains
     * @param leftSetpoint             the setpoint this command should bring the
     *                                 {@link SmartMotorControllerTankDrivetrain}'s left side to
     * @param rightSetpoint            the setpoint this command should bring the
     *                                 {@link SmartMotorControllerTankDrivetrain}'s right side to
     * @param trapezoidProfileSettings the trapezoid profile settings
     */
    public MoveSmartMotorControllerTankDrivetrainTrapezically(SmartMotorControllerTankDrivetrain drivetrain,
                                                              PIDSettings leftPIDSettings, PIDSettings rightPIDSettings,
                                                              FFSettings ffSettings,
                                                              Supplier<Double> leftSetpoint,
                                                              Supplier<Double> rightSetpoint,
                                                              TrapezoidProfileSettings trapezoidProfileSettings) {
        super(drivetrain, leftPIDSettings, rightPIDSettings, ffSettings, UnifiedControlMode.TRAPEZOID_PROFILE,
                leftSetpoint, rightSetpoint);
        this.trapezoidProfileSettings = trapezoidProfileSettings;
    }

    @Override
    public void initialize() {
        drivetrain.configureLoop(leftPIDSettings, rightPIDSettings, ffSettings, trapezoidProfileSettings);
    }

    @Override
    public void execute() {
        drivetrain.pidSet(controlMode, leftSetpoint.get(), rightSetpoint.get(), leftPIDSettings, rightPIDSettings,
                ffSettings, trapezoidProfileSettings);
    }
}
