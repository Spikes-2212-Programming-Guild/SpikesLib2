package spikeslib.motors;

import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.UnifiedControlMode;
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
    public void set(UnifiedControlMode controlMode, double setpoint) {
        motorControllers.forEach(m -> m.set(controlMode, setpoint));
    }

    @Override
    public void stopMotor() {
        motorControllers.forEach(SmartMotorController::stopMotor);
    }

    @Override
    public double get(UnifiedControlMode controlMode) {
        return motorControllers.get(0).get(controlMode);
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
    public boolean atSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return motorControllers.stream().allMatch(m ->
                m.atSetpoint(controlMode, tolerance, setpoint));
    }
}
