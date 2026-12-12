package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.ClosedLoopControlMode;

import java.util.function.Supplier;

public class ClosedLoopCommand extends Command {

    protected final MotoredSubsystem subsystem;
    protected final ClosedLoopControlMode controlMode;
    protected final TrapezoidProfileSettings profile;
    protected final PIDSettings pidSettings;
    protected final FFSettings ffSettings;
    protected final Supplier<Double> setpoint;
    protected final boolean updateLoopPeriodically;
    private double lastTimeNotOnTarget;

    public ClosedLoopCommand(MotoredSubsystem subsystem, ClosedLoopControlMode controlMode,
                             Supplier<Double> setpoint, PIDSettings pidSettings, FFSettings ffSettings,
                             TrapezoidProfileSettings profile, boolean updateLoopPeriodically) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.profile = profile;
        this.setpoint = setpoint;
        this.updateLoopPeriodically = updateLoopPeriodically;
        this.lastTimeNotOnTarget = 0;
    }

    public ClosedLoopCommand(MotoredSubsystem subsystem, ClosedLoopControlMode controlMode,
                             Supplier<Double> setpoint, PIDSettings pidSettings, FFSettings ffSettings,
                             boolean updateLoopPeriodically) {
        this(subsystem, controlMode, setpoint, pidSettings, ffSettings,
                TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS(), updateLoopPeriodically);
    }

    @Override
    public void initialize() {
        subsystem.configureClosedLoop(pidSettings, ffSettings, profile);
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, setpoint.get());
        if (updateLoopPeriodically) {
            subsystem.configureClosedLoop(pidSettings, ffSettings, profile);
        }
    }

    @Override
    public boolean isFinished() {
        if (!subsystem.onSetpoint(controlMode, pidSettings.getTolerance(), setpoint.get())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
            return false;
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= pidSettings.getWaitTime();
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }
}
