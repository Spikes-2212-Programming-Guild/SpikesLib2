package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.motors.unified.UnifiedControlMode;

import java.util.function.Supplier;

public class MoveMotoredSubsystem extends Command {

    protected final MotoredSubsystem subsystem;
    protected final UnifiedControlMode controlMode;
    protected final Supplier<Double> setpoint;

    public MoveMotoredSubsystem(MotoredSubsystem subsystem, UnifiedControlMode controlMode,
                                Supplier<Double> setpoint) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.setpoint = setpoint;
    }

    public MoveMotoredSubsystem(MotoredSubsystem subsystem, Supplier<Double> setpoint) {
        this(subsystem, UnifiedControlMode.DUTY_CYCLE, setpoint);
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, setpoint.get());
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }
}
