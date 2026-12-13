package spikeslib.commandbased.motored;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import spikeslib.control.*;
import spikeslib.motors.smart.unified.OpenLoopControlMode;

import java.util.function.Supplier;

public class ExternalClosedLoopCommand extends Command {

    protected final MotoredSubsystem subsystem;
    protected final OpenLoopControlMode controlMode;
    protected final Supplier<PIDSettings> pidSettings;
    protected final Supplier<FFSettings> ffSettings;
    protected final Supplier<TrapezoidProfileSettings> profileSettings;
    protected final Supplier<Double> setpoint;
    protected final Supplier<Double> source;
    protected final Supplier<Double> tolerance;
    protected final Supplier<Double> waitTime;
    protected final PIDController pidController;
    protected final FFController ffController;
    private double lastTimeNotOnTarget;

    public ExternalClosedLoopCommand(MotoredSubsystem subsystem, OpenLoopControlMode controlMode,
                                     Supplier<Double> source, Supplier<Double> setpoint,
                                     Supplier<PIDSettings> pidSettings, Supplier<FFSettings> ffSettings,
                                     Supplier<TrapezoidProfileSettings> profileSettings,
                                     Supplier<Double> tolerance, Supplier<Double> waitTime) {
        addRequirements(subsystem);
        this.subsystem = subsystem;
        this.controlMode = controlMode;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.profileSettings = profileSettings;
        this.setpoint = setpoint;
        this.source = source;
        this.tolerance = tolerance;
        this.waitTime = waitTime;

        this.lastTimeNotOnTarget = 0;
        this.ffController = new FFController(ffSettings.get());
        this.pidController = PIDSettings.buildController(pidSettings.get());
    }

    public ExternalClosedLoopCommand(MotoredSubsystem subsystem, OpenLoopControlMode controlMode,
                                     Supplier<Double> source, Supplier<Double> setpoint,
                                     Supplier<ClosedLoopSettings> closedLoopSettings) {
        this(subsystem, controlMode, setpoint, source, () -> closedLoopSettings.get().pidSettings(),
                () -> closedLoopSettings.get().ffSettings(), () -> closedLoopSettings.get().profileSettings(),
                () -> closedLoopSettings.get().tolerance(), () -> closedLoopSettings.get().waitTime());
    }


    @Override
    public void initialize() {
        pidController.reset();
    }

    protected void updatePIDAndFFGains() {
        PIDSettings.updateControllerGains(pidController, pidSettings.get());
        ffController.setGains(ffSettings.get());
    }

    protected double calculatePIDAndFFValues() {
        double pid = pidController.calculate(source.get(), setpoint.get());
        double ff = ffController.calculate(source.get(), setpoint.get());
        return pid + ff;
    }

    @Override
    public void execute() {
        updatePIDAndFFGains();
        subsystem.set(controlMode, calculatePIDAndFFValues());
    }

    @Override
    public boolean isFinished() {
        if (!MathUtil.isNear(setpoint.get(), source.get(), tolerance.get())) {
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