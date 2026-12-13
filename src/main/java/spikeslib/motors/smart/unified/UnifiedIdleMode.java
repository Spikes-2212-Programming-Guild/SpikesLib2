package spikeslib.motors.smart.unified;

import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.config.SparkBaseConfig;

public enum UnifiedIdleMode {

    BRAKE(NeutralModeValue.Brake, SparkBaseConfig.IdleMode.kBrake),
    COAST(NeutralModeValue.Coast, SparkBaseConfig.IdleMode.kCoast);

    private final SparkBaseConfig.IdleMode sparkIdleMode;
    private final NeutralModeValue talonFXNeutralMode;

    UnifiedIdleMode(NeutralModeValue talonFXIdleMode, SparkBaseConfig.IdleMode sparkIdleMode) {
        this.talonFXNeutralMode = talonFXIdleMode;
        this.sparkIdleMode = sparkIdleMode;
    }

    public SparkBaseConfig.IdleMode getSparkIdleMode() {
        return sparkIdleMode;
    }

    public NeutralModeValue getTalonFXIdleMode() {
        return talonFXNeutralMode;
    }
}
