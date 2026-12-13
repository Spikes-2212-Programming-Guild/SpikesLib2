package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.ClosedLoopSettings;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.unified.ClosedLoopControlMode;

import java.util.function.Supplier;

public class ClosedLoopCommand extends Command {

    protected final MotoredSubsystem subsystem;
    protected final ClosedLoopControlMode controlMode;
    protected final Supplier<Double> setpoint;
    protected final Supplier<PIDSettings> pidSettings;
    protected final Supplier<FFSettings> ffSettings;
    protected final Supplier<TrapezoidProfileSettings> profileSettings;
    protected final Supplier<Double> tolerance;
    protected final Supplier<Double> waitTime;
    private double lastTimeNotOnTarget;

    public ClosedLoopCommand(MotoredSubsystem subsystem, ClosedLoopControlMode controlMode,
                             Supplier<Double> setpoint, Supplier<PIDSettings> pidSettings,
                             Supplier<FFSettings> ffSettings, Supplier<TrapezoidProfileSettings> profileSettings,
                             Supplier<Double> tolerance, Supplier<Double> waitTime) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.setpoint = setpoint;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.profileSettings = profileSettings;
        this.tolerance = tolerance;
        this.waitTime = waitTime;
        this.lastTimeNotOnTarget = 0;
    }

    public ClosedLoopCommand(MotoredSubsystem subsystem, ClosedLoopControlMode controlMode,
                             Supplier<Double> setpoint, Supplier<ClosedLoopSettings> closedLoopSettings) {
        this(subsystem, controlMode, setpoint, () -> closedLoopSettings.get().pidSettings(),
                () -> closedLoopSettings.get().ffSettings(), () -> closedLoopSettings.get().profileSettings(),
                () -> closedLoopSettings.get().tolerance(), () -> closedLoopSettings.get().waitTime());
    }

    @Override
    public void initialize() {
        updateClosedLoop();
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, setpoint.get());
        updateClosedLoop();
    }

    protected void updateClosedLoop() {
        subsystem.configureClosedLoop(pidSettings.get(), ffSettings.get(), profileSettings.get());
    }

    @Override
    public boolean isFinished() {
        if (!subsystem.onSetpoint(controlMode, tolerance.get(), setpoint.get())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
            return false;
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= waitTime.get();
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }
}
