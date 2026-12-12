package spikeslib.commandbased.smart;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.UnifiedControlMode;

import java.util.function.Supplier;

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

    public MoveSmartMotoredSubsystem(SmartMotoredSubsystem subsystem, UnifiedControlMode controlMode,
                                     Supplier<Double> setpoint) {
        this(subsystem, PIDSettings.EMPTY_PID_SETTINGS(), FFSettings.EMPTY_FF_SETTINGS(),
                controlMode, setpoint, false);
    }

    @Override
    public void initialize() {
        subsystem.configureClosedLoop(pidSettings, ffSettings, trapezoidProfileSettings);
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, setpoint.get());
        if (updatePeriodically) {
            subsystem.configureClosedLoop(pidSettings, ffSettings, trapezoidProfileSettings);
        }
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }

    @Override
    public boolean isFinished() {
        if (!subsystem.onSetpoint(controlMode, pidSettings.getTolerance(), setpoint.get())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= pidSettings.getWaitTime();
    }
}
