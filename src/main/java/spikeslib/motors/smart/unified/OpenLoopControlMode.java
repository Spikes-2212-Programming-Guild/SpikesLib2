package spikeslib.motors.smart.unified;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.revrobotics.spark.SparkBase;

import java.util.function.Function;

public enum OpenLoopControlMode implements UnifiedControlMode {

    CURRENT(TorqueCurrentFOC::new, SparkBase.ControlType.kCurrent),
    DUTY_CYCLE(DutyCycleOut::new, SparkBase.ControlType.kDutyCycle),
    VOLTAGE(VoltageOut::new, SparkBase.ControlType.kVoltage);

    private final Function<Double, ControlRequest> talonFXRequest;
    private final SparkBase.ControlType sparkMax;

    OpenLoopControlMode(Function<Double, ControlRequest> talonFXRequest, SparkBase.ControlType sparkMax) {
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
