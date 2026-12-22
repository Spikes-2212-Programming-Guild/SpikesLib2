package spikeslib.commandbased.motored;

import spikeslib.commandbased.DashboardSubsystem;
import spikeslib.control.ClosedLoopSettings;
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

    public void setClosedLoopSettings(ClosedLoopSettings closedLoopSettings) {
        setClosedLoopSettings(closedLoopSettings.pidSettings(),
                closedLoopSettings.ffSettings(), TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS);
    }

    public boolean canMove() {
        return true;
    }

    /**
     * sets the current setpoint depending on the setpoint type (i.e. velocity, position)
     */
    public void set(SetpointType controlMode, double setpoint) {
        smartMotorControllerGroup.set(controlMode, setpoint);
    }

    /**
     * sets the current setpoint depending on the control type (i.e. voltage, duty cycle)
     */
    public void set(ControlType controlType, double setpoint) {
        smartMotorControllerGroup.set(controlType, setpoint);
    }

    /**
     * @return the current source depending on the setpoint type (i.e. velocity, position)
     */
    public double get(SetpointType setpointType) {
        return smartMotorControllerGroup.get(setpointType);
    }

    /**
     * @return the current source depending on the control type (i.e. voltage, duty cycle)
     */
    public double get(ControlType controlType) {
        return smartMotorControllerGroup.get(controlType);
    }

    public void stop() {
        smartMotorControllerGroup.stopMotor();
    }

    public boolean atSetpoint(SetpointType setpointType, double tolerance, double setpoint) {
        return smartMotorControllerGroup.atSetpoint(setpointType, tolerance, setpoint);
    }
}
