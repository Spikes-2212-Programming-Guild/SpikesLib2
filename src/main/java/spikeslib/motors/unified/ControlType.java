package spikeslib.motors.unified;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.revrobotics.spark.SparkBase;

import java.util.function.Function;

// TODO - consider renaming
public enum ControlType {

    VOLTAGE(VoltageOut::new, SparkBase.ControlType.kVoltage),
    DUTY_CYCLE(DutyCycleOut::new, SparkBase.ControlType.kDutyCycle);

    private final Function<Double, ControlRequest> talonFXRequest;
    private final SparkBase.ControlType sparkControlType;

    ControlType(Function<Double, ControlRequest> talonFXRequest, SparkBase.ControlType sparkControlType) {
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
