package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj.Timer;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.SetpointSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.UnifiedControlMode;

import java.util.function.Supplier;

// TODO - make sure periodically updating the loop isn't too computationally heavy (and that the motor cache is enough)
public class MoveMotoredSubsystemWithPID extends MoveMotoredSubsystem {

    protected final Supplier<PIDSettings> pidSettings;
    protected final Supplier<FFSettings> ffSettings;
    protected final Supplier<TrapezoidProfileSettings> trapezoidSettings;
    protected final Supplier<SetpointSettings> setpointSettings;
    private double lastTimeNotOnTarget;

    public MoveMotoredSubsystemWithPID(MotoredSubsystem subsystem, UnifiedControlMode controlMode,
                                       Supplier<Double> setpoint, Supplier<PIDSettings> pidSettings,
                                       Supplier<FFSettings> ffSettings,
                                       Supplier<TrapezoidProfileSettings> trapezoidSettings,
                                       Supplier<SetpointSettings> setpointSettings) {
        super(subsystem, controlMode, setpoint);
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.trapezoidSettings = trapezoidSettings;
        this.setpointSettings = setpointSettings;
    }

    @Override
    public void initialize() {
        updateClosedLoopSettings();
        lastTimeNotOnTarget = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        super.execute();
        updateClosedLoopSettings();
    }

    protected void updateClosedLoopSettings() {
        subsystem.setClosedLoopSettings(pidSettings.get(), ffSettings.get(), trapezoidSettings.get());
    }

    public boolean isFinished() {
        if (!subsystem.atSetpoint(controlMode, setpointSettings.get().tolerance(), setpoint.get())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
            return false;
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= setpointSettings.get().waitTime();
    }
}
