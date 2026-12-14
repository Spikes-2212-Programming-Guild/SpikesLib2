package spikeslib.motors.unified;

import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.revrobotics.spark.SparkBase;

import java.util.function.Function;

/**
 * A wrapper for the REV motor controllers and the {@link TalonFX} control modes.
 *
 * @author Yoel Perman Brilliant
 * @see ControlModeValue
 * @see SparkBase.ControlType
 */
// TODO - maybe change it so it only includes closed-loop control modes?
public enum UnifiedControlMode {

    CURRENT(TorqueCurrentFOC::new, SparkBase.ControlType.kCurrent),
    DUTY_CYCLE(DutyCycleOut::new, SparkBase.ControlType.kDutyCycle),
    VOLTAGE(VoltageOut::new, SparkBase.ControlType.kVoltage),
    TRAPEZOID_PROFILE(MotionMagicVoltage::new, SparkBase.ControlType.kMAXMotionPositionControl),
    POSITION(PositionVoltage::new, SparkBase.ControlType.kPosition),
    VELOCITY(VelocityVoltage::new, SparkBase.ControlType.kVelocity);

    private final Function<Double, ControlRequest> talonFXRequest;
    private final SparkBase.ControlType sparkControlType;

    UnifiedControlMode(Function<Double, ControlRequest> talonFXRequest, SparkBase.ControlType sparkControlType) {
        this.talonFXRequest = talonFXRequest;
        this.sparkControlType = sparkControlType;
    }

    public ControlRequest toTalonFXRequest(double setpoint) {
        return talonFXRequest.apply(setpoint);
    }

    public SparkBase.ControlType toSparkControlType() {
        return sparkControlType;
    }
}
