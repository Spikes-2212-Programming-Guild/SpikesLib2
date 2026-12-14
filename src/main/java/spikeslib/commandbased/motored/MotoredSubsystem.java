package spikeslib.commandbased.motored;

import spikeslib.commandbased.DashboardSubsystem;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.SmartMotorController;
import spikeslib.motors.SmartMotorControllerGroup;
import spikeslib.motors.unified.UnifiedControlMode;

public class MotoredSubsystem extends DashboardSubsystem {

    protected final SmartMotorControllerGroup smartMotorControllerGroup;

    public MotoredSubsystem(String namespaceName, boolean updateNamespacePeriodically,
                            SmartMotorController... smartMotorControllers) {
        super(namespaceName, updateNamespacePeriodically);
        this.smartMotorControllerGroup = new SmartMotorControllerGroup(smartMotorControllers);
    }

    public MotoredSubsystem(String namespaceName, SmartMotorController... smartMotorControllers) {
        super(namespaceName);
        this.smartMotorControllerGroup = new SmartMotorControllerGroup(smartMotorControllers);
    }

    public void setClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings,
                                      TrapezoidProfileSettings trapezoidSettings) {
        smartMotorControllerGroup.setClosedLoopSettings(pidSettings, ffSettings, trapezoidSettings);
    }

    public void set(UnifiedControlMode controlMode, double setpoint) {
        smartMotorControllerGroup.set(controlMode, setpoint);
    }

    public double get(UnifiedControlMode controlMode) {
        return smartMotorControllerGroup.get(controlMode);
    }

    public void stop() {
        smartMotorControllerGroup.stopMotor();
    }

    public boolean atSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return smartMotorControllerGroup.atSetpoint(controlMode, tolerance, setpoint);
    }
}
