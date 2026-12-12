package spikeslib.commandbased.motored;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.motors.smart.OpenLoopControlMode;

import java.util.function.Supplier;

public class OpenLoopCommand extends Command {

    protected final MotoredSubsystem subsystem;
    protected final OpenLoopControlMode controlMode;
    protected final Supplier<Double> setpoint;
    protected final Supplier<Double> tolerance;
    protected final Supplier<Double> waitTime;
    private double lastTimeNotOnTarget;

    public OpenLoopCommand(MotoredSubsystem subsystem, OpenLoopControlMode controlMode,
                           Supplier<Double> setpoint, Supplier<Double> tolerance, Supplier<Double> waitTime) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.setpoint = setpoint;
        this.tolerance = tolerance;
        this.waitTime = waitTime;
        this.lastTimeNotOnTarget = 0;
    }

    public OpenLoopCommand(MotoredSubsystem subsystem, OpenLoopControlMode controlMode,
                           Supplier<Double> setpoint) {
        this(subsystem, controlMode, setpoint, () -> 0.0, () -> 0.0);
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, setpoint.get());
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
