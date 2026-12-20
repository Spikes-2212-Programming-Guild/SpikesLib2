package spikeslib.commandbased.motored;

import spikeslib.commandbased.TelemetryCommand;
import spikeslib.motors.unified.ControlType;

import java.util.function.Supplier;

/**
 * A command that moves a MotoredSubsystem with a control type (i.e. Voltage, DutyCycle) and setpoint
 * <p>
 * it only stops when canMove() is false (the default is always true, can be overloaded)
 * and it stops the subsystem when the command ends
 */
public class MoveMotoredSubsystem extends TelemetryCommand {

    protected final MotoredSubsystem subsystem;
    protected final ControlType controlType;
    protected final Supplier<Double> setpoint;

    public MoveMotoredSubsystem(String commandName, MotoredSubsystem subsystem, ControlType controlType,
                                Supplier<Double> setpoint) {
        super(commandName);
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlType = controlType;
        this.setpoint = setpoint;
    }

    public MoveMotoredSubsystem(String commandName, MotoredSubsystem subsystem, Supplier<Double> setpoint) {
        this(commandName, subsystem, ControlType.DUTY_CYCLE, setpoint);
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
        super.end(interrupted);
        subsystem.stop();
    }
}
