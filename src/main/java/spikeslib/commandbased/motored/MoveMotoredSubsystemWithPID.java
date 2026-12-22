package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj.Timer;
import spikeslib.commandbased.TelemetryCommand;
import spikeslib.control.*;
import spikeslib.motors.unified.SetpointType;

import java.util.function.Supplier;

// TODO - make sure periodically updating the loop isn't too computationally heavy (and that the motor cache is enough)

/**
 * A command that moves a MotoredSubsystem using a closed control loop on the motor controllers
 * it gets a setpoint and a setpoint type (i.e. Velocity, Position)
 */
public class MoveMotoredSubsystemWithPID extends TelemetryCommand {

    protected final MotoredSubsystem subsystem;
    protected final SetpointType setpointType;
    protected final Supplier<Double> setpoint;
    protected final Supplier<PIDSettings> pidSettings;
    protected final Supplier<FFSettings> ffSettings;
    protected final Supplier<TrapezoidProfileSettings> trapezoidSettings;
    protected final Supplier<SetpointSettings> setpointSettings;
    private double lastTimeNotOnTarget;

    public MoveMotoredSubsystemWithPID(String commandName, MotoredSubsystem subsystem, SetpointType setpointType,
                                       Supplier<Double> setpoint, Supplier<PIDSettings> pidSettings,
                                       Supplier<FFSettings> ffSettings,
                                       Supplier<TrapezoidProfileSettings> trapezoidSettings,
                                       Supplier<SetpointSettings> setpointSettings) {
        super(commandName);
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.setpointType = setpointType;
        this.setpoint = setpoint;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.trapezoidSettings = trapezoidSettings;
        this.setpointSettings = setpointSettings;
    }

    public MoveMotoredSubsystemWithPID(String commandName, MotoredSubsystem subsystem, SetpointType setpointType,
                                       Supplier<Double> setpoint, Supplier<PIDSettings> pidSettings,
                                       Supplier<FFSettings> ffSettings,
                                       Supplier<SetpointSettings> setpointSettings) {
        this(commandName, subsystem, setpointType, setpoint, pidSettings, ffSettings,
                () -> TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS, setpointSettings);
    }

    public MoveMotoredSubsystemWithPID(String commandName, MotoredSubsystem subsystem, SetpointType setpointType,
                                       Supplier<Double> setpoint, Supplier<ClosedLoopSettings> closedLoopSettings) {
        this(commandName, subsystem, setpointType, setpoint, () -> closedLoopSettings.get().pidSettings(),
                () -> closedLoopSettings.get().ffSettings(),
                () -> TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS,
                () -> closedLoopSettings.get().setpointSettings());
    }

    @Override
    public void initialize() {
        super.initialize();
        updateClosedLoopSettings();
        lastTimeNotOnTarget = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        subsystem.set(setpointType, setpoint.get());
        updateClosedLoopSettings();
    }

    protected void updateClosedLoopSettings() {
        subsystem.setClosedLoopSettings(pidSettings.get(), ffSettings.get(), trapezoidSettings.get());
    }

    public boolean isFinished() {
        if (!subsystem.canMove()) return true;
        if (!subsystem.atSetpoint(setpointType, setpointSettings.get().tolerance(), setpoint.get())) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
            return false;
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= setpointSettings.get().waitTime();
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        subsystem.stop();
    }
}
