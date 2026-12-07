package spikeslib.commandbased.smart;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.UnifiedControlMode;

import java.util.function.Supplier;

/**
 * A command that moves a {@link SmartMotoredSubsystem} using its master motor controller's control loops.
 *
 * @author Yoel Perman Brilliant
 * @see SmartMotoredSubsystem
 */
public class MoveSmartMotoredSubsystem extends Command {

    protected final SmartMotoredSubsystem subsystem;
    protected final TrapezoidProfileSettings trapezoidProfileSettings;
    protected final PIDSettings pidSettings;
    protected final FFSettings ffSettings;
    protected final UnifiedControlMode controlMode;
    protected final Supplier<Double> setpoint;
    protected final boolean updatePeriodically;
    private double lastTimeNotOnTarget;

    public MoveSmartMotoredSubsystem(SmartMotoredSubsystem subsystem, PIDSettings pidSettings,
                                     FFSettings ffSettings,
                                     TrapezoidProfileSettings trapezoidProfileSettings,
                                     UnifiedControlMode controlMode, Supplier<Double> setpoint,
                                     boolean updatePeriodically) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.trapezoidProfileSettings = trapezoidProfileSettings;
        this.setpoint = setpoint;
        this.updatePeriodically = updatePeriodically;
        this.lastTimeNotOnTarget = 0;
    }

    public MoveSmartMotoredSubsystem(SmartMotoredSubsystem subsystem, PIDSettings pidSettings,
                                     FFSettings ffSettings,
                                     UnifiedControlMode controlMode, Supplier<Double> setpoint,
                                     boolean updatePeriodically) {
        this(subsystem, pidSettings, ffSettings, TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS,
                controlMode, setpoint, updatePeriodically);
    }

    @Override
    public void initialize() {
        subsystem.configureLoop(pidSettings, ffSettings, trapezoidProfileSettings);
    }

    /**
     * Updates any control loops running on the subsystem.
     */
    @Override
    public void execute() {
        subsystem.pidSet(controlMode, setpoint.get(),
                pidSettings, ffSettings, trapezoidProfileSettings, updatePeriodically);
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.finish();
    }

    @Override
    public boolean isFinished() {
        if (!subsystem.onTarget(controlMode, pidSettings.getTolerance(), setpoint.get()) ||
                !subsystem.canMove(subsystem.getSpeed())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= pidSettings.getWaitTime();
    }
}
