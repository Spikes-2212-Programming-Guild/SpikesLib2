package spikeslib.commandbased.motored;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import spikeslib.control.*;
import spikeslib.motors.unified.ControlType;

import java.util.function.Supplier;

// TODO - make sure periodically updating the loop isn't too computationally heavy
public class MoveMotoredSubsystemWithExternalPID extends MoveMotoredSubsystem {

    protected final PIDController pidController;
    protected final FFController ffController;
    protected final Supplier<Double> source;
    protected final Supplier<PIDSettings> pidSettings;
    protected final Supplier<FFSettings> ffSettings;
    protected final Supplier<TrapezoidProfileSettings> trapezoidSettings;
    protected final Supplier<SetpointSettings> setpointSettings;
    private double lastTimeNotOnTarget;

    public MoveMotoredSubsystemWithExternalPID(MotoredSubsystem subsystem, ControlType controlType,
                                               Supplier<Double> setpoint, Supplier<Double> source,
                                               Supplier<PIDSettings> pidSettings, Supplier<FFSettings> ffSettings,
                                               Supplier<TrapezoidProfileSettings> trapezoidSettings,
                                               Supplier<SetpointSettings> setpointSettings) {
        super(subsystem, controlType, setpoint);
        this.source = source;
        this.pidSettings = pidSettings;
        this.ffSettings = ffSettings;
        this.trapezoidSettings = trapezoidSettings;
        this.setpointSettings = setpointSettings;
        this.pidController = PIDSettings.buildController(pidSettings.get());
        this.ffController = new FFController(ffSettings.get());
    }

    public MoveMotoredSubsystemWithExternalPID(MotoredSubsystem subsystem, Supplier<Double> setpoint,
                                               Supplier<Double> source, Supplier<PIDSettings> pidSettings,
                                               Supplier<FFSettings> ffSettings,
                                               Supplier<TrapezoidProfileSettings> trapezoidSettings,
                                               Supplier<SetpointSettings> setpointSettings) {
        this(subsystem, ControlType.VOLTAGE, setpoint, source, pidSettings, ffSettings, trapezoidSettings,
                setpointSettings);
    }

    public MoveMotoredSubsystemWithExternalPID(MotoredSubsystem subsystem, Supplier<Double> setpoint,
                                               Supplier<Double> source, Supplier<PIDSettings> pidSettings,
                                               Supplier<FFSettings> ffSettings,
                                               Supplier<TrapezoidProfileSettings> trapezoidSettings,
                                               Supplier<SetpointSettings> setpointSettings,
                                               double minimumInput, double maximumInput) {
        this(subsystem, setpoint, source, pidSettings, ffSettings, trapezoidSettings, setpointSettings);
        pidController.enableContinuousInput(minimumInput, maximumInput);
    }

    public MoveMotoredSubsystemWithExternalPID(MotoredSubsystem subsystem, Supplier<Double> setpoint,
                                               Supplier<Double> source, Supplier<PIDSettings> pidSettings,
                                               Supplier<FFSettings> ffSettings,
                                               Supplier<SetpointSettings> setpointSettings) {
        this(subsystem, setpoint, source, pidSettings, ffSettings,
                () -> TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS, setpointSettings);
    }

    @Override
    public void initialize() {
        updateClosedLoopSettings();
        lastTimeNotOnTarget = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        subsystem.set(controlType, calculatePIDAndFFValues());
        updateClosedLoopSettings();
    }

    protected double calculatePIDAndFFValues() {
        double pid = pidController.calculate(source.get(), setpoint.get());
        double ff = ffController.calculate(source.get(), setpoint.get());
        return pid + ff;
    }

    protected void updateClosedLoopSettings() {
        PIDSettings.updateControllerGains(pidController, pidSettings.get());
        ffController.setGains(ffSettings.get());
    }

    public boolean isFinished() {
        if (!subsystem.canMove()) return true;
        if (Math.abs(pidController.getError()) <= setpointSettings.get().tolerance()) {
            lastTimeNotOnTarget = Timer.getFPGATimestamp();
            return false;
        }
        return Timer.getFPGATimestamp() - lastTimeNotOnTarget >= setpointSettings.get().waitTime();
    }

    @Override
    public void end(boolean interrupted) {
        subsystem.stop();
    }
}
