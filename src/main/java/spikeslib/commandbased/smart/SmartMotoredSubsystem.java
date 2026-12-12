package spikeslib.commandbased.smart;

import spikeslib.commandbased.DashboardSubsystem;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.SmartMotorController;
import spikeslib.motors.smart.SmartMotorControllerGroup;
import spikeslib.motors.smart.UnifiedControlMode;
import spikeslib.motors.smart.UnifiedIdleMode;

// TODO - maybe make it implement "GenericSubsystem"
public class SmartMotoredSubsystem extends DashboardSubsystem {

    protected final SmartMotorControllerGroup smartMotorControllerGroup;

    public SmartMotoredSubsystem(String namespaceName, SmartMotorController... smartMotorControllers) {
        super(namespaceName);
        this.smartMotorControllerGroup = new SmartMotorControllerGroup(smartMotorControllers);
    }

    public void configurePID(PIDSettings pidSettings) {
        smartMotorControllerGroup.configurePID(pidSettings);
    }

    public void configureFF(FFSettings ffSettings) {
        smartMotorControllerGroup.configureFF(ffSettings);
    }

    public void configureTrapezoid(TrapezoidProfileSettings trapezoidProfileSettings) {
        smartMotorControllerGroup.configureTrapezoid(trapezoidProfileSettings);
    }

    public void configureClosedLoop(PIDSettings pidSettings, FFSettings ffSettings,
                                    TrapezoidProfileSettings trapezoidProfileSettings) {
        smartMotorControllerGroup.configureClosedLoop(pidSettings, ffSettings, trapezoidProfileSettings);
    }

    public void set(UnifiedControlMode controlMode, double setpoint) {
        smartMotorControllerGroup.set(controlMode, setpoint);
    }

    public double get(UnifiedControlMode controlMode) {
        return smartMotorControllerGroup.get(controlMode);
    }

    public void stop() {
        smartMotorControllerGroup.stop();
    }

    public void setIdleMode(UnifiedIdleMode idleMode) {
        smartMotorControllerGroup.setIdleMode(idleMode);
    }

    public void setEncoderPosition(double encoderPosition) {
        smartMotorControllerGroup.setEncoderPosition(encoderPosition);
    }

    public boolean onSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return smartMotorControllerGroup.onSetpoint(controlMode, tolerance, setpoint);
    }
}
