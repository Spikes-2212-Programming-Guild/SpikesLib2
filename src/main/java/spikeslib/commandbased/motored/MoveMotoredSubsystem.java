package spikeslib.commandbased.motored;

import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.motors.unified.ControlType;

import java.util.function.Supplier;

public class MoveMotoredSubsystem extends Command {

    protected final MotoredSubsystem subsystem;
    protected final ControlType controlType;
    protected final Supplier<Double> setpoint;

    public MoveMotoredSubsystem(MotoredSubsystem subsystem, ControlType controlType,
                                Supplier<Double> setpoint) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlType = controlType;
        this.setpoint = setpoint;
    }

    public MoveMotoredSubsystem(MotoredSubsystem subsystem, Supplier<Double> setpoint) {
        this(subsystem, ControlType.DUTY_CYCLE, setpoint);
    }

    @Override
    public void execute() {
        subsystem.set(controlType, setpoint.get());
    }

    @Override
    public boolean isFinished() {
        return !subsystem.canMove();
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }
}
