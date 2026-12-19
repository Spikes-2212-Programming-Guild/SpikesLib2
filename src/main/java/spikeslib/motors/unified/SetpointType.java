package spikeslib.motors.unified;

import com.ctre.phoenix6.controls.*;
import com.revrobotics.spark.SparkBase;

import java.util.function.Function;

// TODO - consider renaming
public enum SetpointType {

    TRAPEZOID_PROFILE(MotionMagicVoltage::new, SparkBase.ControlType.kMAXMotionPositionControl),
    POSITION(PositionVoltage::new, SparkBase.ControlType.kPosition),
    VELOCITY(VelocityVoltage::new, SparkBase.ControlType.kVelocity),
    CURRENT(TorqueCurrentFOC::new, SparkBase.ControlType.kCurrent);

    private final Function<Double, ControlRequest> talonFXRequest;
    private final SparkBase.ControlType sparkControlType;

    SetpointType(Function<Double, ControlRequest> talonFXRequest, SparkBase.ControlType sparkControlType) {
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
