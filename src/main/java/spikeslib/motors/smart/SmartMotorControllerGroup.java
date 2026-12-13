package spikeslib.motors.smart;

import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.smart.unified.UnifiedControlMode;
import spikeslib.motors.smart.unified.UnifiedIdleMode;

import java.util.List;

public class SmartMotorControllerGroup implements SmartMotorController {

    protected final List<? extends SmartMotorController> motorControllers;

    public SmartMotorControllerGroup(SmartMotorController... motorControllers) {
        this.motorControllers = List.of(motorControllers);
    }

    @Override
    public void configurePID(PIDSettings pidSettings) {
        motorControllers.forEach(m -> m.configurePID(pidSettings));
    }

    @Override
    public void configureFF(FFSettings ffSettings) {
        motorControllers.forEach(m -> m.configureFF(ffSettings));
    }

    @Override
    public void configureTrapezoid(TrapezoidProfileSettings settings) {
        motorControllers.forEach(m -> m.configureTrapezoid(settings));
    }


    @Override
    public void set(UnifiedControlMode controlMode, double setpoint) {
        motorControllers.forEach(m -> m.set(controlMode, setpoint));
    }

    @Override
    public void stop() {
        motorControllers.forEach(SmartMotorController::stop);
    }

    @Override
    public double get(UnifiedControlMode controlMode) {
        return motorControllers.get(0).get(controlMode);
    }

    @Override
    public void restoreFactoryDefaults() {
        motorControllers.forEach(SmartMotorController::restoreFactoryDefaults);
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
    public boolean onSetpoint(UnifiedControlMode controlMode, double tolerance, double setpoint) {
        return motorControllers.stream().allMatch(m ->
                m.onSetpoint(controlMode, tolerance, setpoint));
    }
}
