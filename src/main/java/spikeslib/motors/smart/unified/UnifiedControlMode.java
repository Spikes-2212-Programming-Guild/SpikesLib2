package spikeslib.motors.smart.unified;

import com.ctre.phoenix6.controls.ControlRequest;
import com.revrobotics.spark.SparkBase;

public sealed interface UnifiedControlMode permits OpenLoopControlMode, ClosedLoopControlMode {

    ControlRequest toTalonFXRequest(double setpoint);

    SparkBase.ControlType toSparkControlType();
}
