package spikeslib.commandbased.motored;

import spikeslib.commandbased.DashboardSubsystem;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.SmartMotorController;
import spikeslib.motors.SmartMotorControllerGroup;
import spikeslib.motors.unified.ControlType;
import spikeslib.motors.unified.SetpointType;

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

    public void set(SetpointType controlMode, double setpoint) {
        smartMotorControllerGroup.set(controlMode, setpoint);
    }

    public void set(ControlType controlMode, double setpoint) {
        smartMotorControllerGroup.set(controlMode, setpoint);
    }

    /**
     * @return the current source depending on the control mode (i.e. velocity, position)
     */
    public double get(SetpointType setpointType) {
        return smartMotorControllerGroup.get(setpointType);
    }

    public double get(ControlType controlMode) {
        return smartMotorControllerGroup.get(controlMode);
    }

    public void stop() {
        smartMotorControllerGroup.stopMotor();
    }

    public boolean atSetpoint(SetpointType controlMode, double tolerance, double setpoint) {
        return smartMotorControllerGroup.atSetpoint(controlMode, tolerance, setpoint);
    }
}
