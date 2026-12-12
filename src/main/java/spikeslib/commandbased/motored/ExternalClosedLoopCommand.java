package spikeslib.commandbased.motored;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.FFController;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.OpenLoopControlMode;

import java.util.function.Supplier;

public class ExternalClosedLoopCommand extends Command {

    protected final MotoredSubsystem subsystem;
    protected final OpenLoopControlMode controlMode;
    protected final PIDSettings pidSettings;
    protected final FFSettings ffSettings;
    protected final TrapezoidProfileSettings profile;
    protected final Supplier<Double> setpoint;
    protected final Supplier<Double> source;
    protected final boolean updateLoopPeriodically;
    protected final PIDController pidController;
    protected final FFController ffController;
    private double lastTimeNotOnTarget;

    public ExternalClosedLoopCommand(MotoredSubsystem subsystem, OpenLoopControlMode controlMode,
                                     Supplier<Double> source, Supplier<Double> setpoint,
                                     PIDSettings pidSettings, FFSettings ffSettings,
                                     TrapezoidProfileSettings profile, boolean updateLoopPeriodically) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.profile = profile;
        this.setpoint = setpoint;
        this.source = source;
        this.updateLoopPeriodically = updateLoopPeriodically;
        this.lastTimeNotOnTarget = 0;
        this.ffController = new FFController(ffSettings);
        this.pidController = new PIDController(pidSettings.getkP(), pidSettings.getkI(), pidSettings.getkD());
    }

    @Override
    public void initialize() {
        pidController.reset();
    }

    protected double calculatePIDAndFFValues() {
        pidController.setTolerance(pidSettings.getTolerance());
        pidController.setPID(pidSettings.getkP(), pidSettings.getkI(), pidSettings.getkD());
        pidController.setIZone(pidSettings.getIZone());
        ffController.setGains(ffSettings);

        double pid = pidController.calculate(source.get(), setpoint.get());
        double ff = ffController.calculate(source.get(), setpoint.get());
        return pid + ff;
    }

    @Override
    public void execute() {
        subsystem.set(controlMode, calculatePIDAndFFValues());
    }

    @Override
    public boolean isFinished() {
        if (!pidController.atSetpoint()) {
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