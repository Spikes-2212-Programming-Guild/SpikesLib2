package spikeslib.motors.smart.unified;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.revrobotics.spark.SparkBase;

import java.util.function.Function;

public enum ClosedLoopControlMode implements UnifiedControlMode {

    TRAPEZOID_PROFILE(MotionMagicVoltage::new, SparkBase.ControlType.kMAXMotionPositionControl),
    POSITION(PositionVoltage::new, SparkBase.ControlType.kPosition),
    VELOCITY(VelocityVoltage::new, SparkBase.ControlType.kVelocity);

    private final Function<Double, ControlRequest> talonFXRequest;
    private final SparkBase.ControlType sparkMax;

    ClosedLoopControlMode(Function<Double, ControlRequest> talonFXRequest, SparkBase.ControlType sparkMax) {
        this.talonFXRequest = talonFXRequest;
        this.sparkMax = sparkMax;
    }

    @Override
    public ControlRequest toTalonFXRequest(double setpoint) {
        return talonFXRequest.apply(setpoint);
    }

    @Override
    public SparkBase.ControlType toSparkControlType() {
        return sparkMax;
    }
}
