package spikeslib.motors;

import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.ControlType;
import spikeslib.motors.unified.SetpointType;
import spikeslib.motors.unified.UnifiedIdleMode;

import java.util.List;

public class SmartMotorControllerGroup implements SmartMotorController {

    protected final List<? extends SmartMotorController> motorControllers;

    public SmartMotorControllerGroup(SmartMotorController... motorControllers) {
        this.motorControllers = List.of(motorControllers);
    }

    @Override
    public void setPIDSettings(PIDSettings pidSettings) {
        motorControllers.forEach(m -> m.setPIDSettings(pidSettings));
    }

    @Override
    public void setFFSettings(FFSettings ffSettings) {
        motorControllers.forEach(m -> m.setFFSettings(ffSettings));
    }

    @Override
    public void setTrapezoidSettings(TrapezoidProfileSettings settings) {
        motorControllers.forEach(m -> m.setTrapezoidSettings(settings));
    }

    @Override
    public void set(SetpointType setpointType, double setpoint) {
        motorControllers.forEach(m -> m.set(setpointType, setpoint));
    }

    @Override
    public void set(ControlType controlType, double setpoint) {
        motorControllers.forEach(m -> m.set(controlType, setpoint));
    }

    @Override
    public void stopMotor() {
        motorControllers.forEach(SmartMotorController::stopMotor);
    }

    @Override
    public double get(ControlType controlType) {
        return motorControllers.get(0).get(controlType);
    }

    @Override
    public double get(SetpointType setpointType) {
        return motorControllers.get(0).get(setpointType);
    }

    @Override
    public void resetMotorConfig() {
        motorControllers.forEach(SmartMotorController::resetMotorConfig);
    }

    @Override
    public void setInverted(boolean inverted) {
        motorControllers.forEach(m -> m.setInverted(inverted));
    }

    @Override
    public boolean getInverted() {
        return motorControllers.get(0).getInverted();
    }

    @Override
    public void setIdleMode(UnifiedIdleMode idleMode) {
        motorControllers.forEach(m -> m.setIdleMode(idleMode));
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        motorControllers.forEach(m -> m.setEncoderPosition(encoderPosition));
    }

    @Override
    public boolean atSetpoint(SetpointType controlMode, double tolerance, double setpoint) {
        return motorControllers.stream().allMatch(m ->
                m.atSetpoint(controlMode, tolerance, setpoint));
    }
}
