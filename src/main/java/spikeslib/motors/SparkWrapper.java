
package spikeslib.motors;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkMaxConfigAccessor;
import edu.wpi.first.wpilibj.DriverStation;
import spikeslib.control.FFController;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;
import spikeslib.motors.unified.UnifiedControlMode;
import spikeslib.motors.unified.UnifiedIdleMode;

import java.util.function.Consumer;
import java.util.function.Function;

public class SparkWrapper implements SmartMotorController {

    private final SparkMax sparkMax;
    private SparkMaxConfig sparkConfig;

    private FFController ffController;

    private PIDSettings lastPIDSettings;
    private TrapezoidProfileSettings lastTrapezoidSettings;

    public SparkWrapper(int deviceID) {
        sparkMax = new SparkMax(deviceID, SparkLowLevel.MotorType.kBrushless);
        resetMotorConfig();
    }

    public boolean changeSettings(Consumer<SparkMaxConfig> configurator) {
        SparkMaxConfig updated = new SparkMaxConfig().apply(sparkConfig);
        configurator.accept(updated);
        if (!applySettings(updated, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)) {
            return false;
        }
        sparkConfig = updated;
        lastPIDSettings = null;
        lastTrapezoidSettings = null;
        return true;
    }

    public <T> T getFromSettings(Function<SparkMaxConfigAccessor, T> getter) {
        return getter.apply(sparkMax.configAccessor);
    }

    /**
     * Applies a configuration and reports any errors.
     */
    private boolean applySettings(SparkMaxConfig config, ResetMode resetMode, PersistMode persistMode) {
        REVLibError status = sparkMax.configure(config, resetMode, persistMode);
        return checkStatus(status, "apply configuration");
    }

    private boolean checkStatus(REVLibError status, String operation) {
        if (status != REVLibError.kOk) {
            DriverStation.reportError("SparkMax [" + sparkMax.getDeviceId() + "] failed to "
                    + operation + ": " + status, false);
            return false;
        }
        return true;
    }

    @Override
    public void resetMotorConfig() {
        SparkMaxConfig defaults = new SparkMaxConfig();
        defaults.idleMode(UnifiedIdleMode.COAST.getSparkIdleMode());
        if (!applySettings(defaults, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)) {
            return;
        }
        sparkConfig = defaults;
        ffController = new FFController(FFSettings.EMPTY_FF_SETTINGS);
        lastPIDSettings = null;
        lastTrapezoidSettings = null;
    }

    @Override
    public void setInverted(boolean inverted) {
        changeSettings(c -> c.inverted(inverted));
    }

    @Override
    public boolean getInverted() {
        return sparkMax.configAccessor.getInverted();
    }

    @Override
    public void setIdleMode(UnifiedIdleMode idleMode) {
        changeSettings(c -> c.idleMode(idleMode.getSparkIdleMode()));
    }

    public void setSmartCurrentLimit(int amps) {
        changeSettings(c -> c.smartCurrentLimit(amps));
    }

    public void setOpenLoopRampRate(double seconds) {
        changeSettings(c -> c.openLoopRampRate(seconds));
    }

    public void setClosedLoopRampRate(double seconds) {
        changeSettings(c -> c.closedLoopRampRate(seconds));
    }

    public boolean follow(SparkWrapper master, boolean opposeLeader) {
        return changeSettings(c -> c.follow(master.sparkMax, opposeLeader));
    }

    public boolean follow(SparkWrapper master) {
        return follow(master, false);
    }

    public boolean unfollow() {
        return changeSettings(SparkMaxConfig::disableFollowerMode);
    }

    @Override
    public void setPIDSettings(PIDSettings settings) {
        if (settings.equals(lastPIDSettings)) {
            return;
        }
        boolean success = changeSettings(c -> c.closedLoop
                .pid(settings.kP(), settings.kI(), settings.kD())
                .iZone(settings.iZone())
        );
        if (success) {
            lastPIDSettings = settings;
        }
    }

    @Override
    public void setFFSettings(FFSettings settings) {
        ffController = new FFController(settings);
    }

    protected double calculateFF(double setpoint, double acceleration) {
        double source = switch (ffController.getControlMode()) {
            case LINEAR_POSITION, ANGULAR_POSITION -> get(UnifiedControlMode.POSITION);
            case LINEAR_VELOCITY, ANGULAR_VELOCITY -> get(UnifiedControlMode.VELOCITY);
        };
        return ffController.calculate(source, setpoint, acceleration);
    }

    protected boolean useFF(UnifiedControlMode controlMode) {
        return switch (controlMode) {
            case CURRENT, DUTY_CYCLE, VOLTAGE -> false;
            case POSITION, VELOCITY, TRAPEZOID_PROFILE -> true;
        };
    }

    @Override
    public void setTrapezoidSettings(TrapezoidProfileSettings settings) {
        if (settings.equals(lastTrapezoidSettings)) {
            return;
        }
        boolean success = changeSettings(c -> c.closedLoop.maxMotion
                .cruiseVelocity(settings.maxVelocity())
                .maxAcceleration(settings.maxAcceleration())
        );
        if (success) {
            lastTrapezoidSettings = settings;
        }
    }

    @Override
    public void setEncoderPosition(double encoderPosition) {
        checkStatus(sparkMax.getEncoder().setPosition(encoderPosition), "set encoder position");
    }

    public boolean setPositionConversionFactor(double factor) {
        return changeSettings(c -> c.encoder.positionConversionFactor(factor));
    }

    public boolean setVelocityConversionFactor(double factor) {
        return changeSettings(c -> c.encoder.velocityConversionFactor(factor));
    }

    public void set(UnifiedControlMode controlMode, double setpoint, double acceleration) {
        double ff = useFF(controlMode) ? calculateFF(setpoint, acceleration) : 0;
        checkStatus(sparkMax.getClosedLoopController().setSetpoint(setpoint, controlMode.toSparkControlType(),
                ClosedLoopSlot.kSlot0, ff), "set motor setpoint");
    }

    @Override
    public void set(UnifiedControlMode controlMode, double setpoint) {
        set(controlMode, setpoint, 0);
    }

    @Override
    public void stopMotor() {
        sparkMax.stopMotor();
    }

    @Override
    public double get(UnifiedControlMode controlMode) {
        return switch (controlMode) {
            case TRAPEZOID_PROFILE, POSITION -> sparkMax.getEncoder().getPosition();
            case VELOCITY -> sparkMax.getEncoder().getVelocity();
            case CURRENT -> sparkMax.getOutputCurrent();
            case DUTY_CYCLE -> sparkMax.getAppliedOutput();
            case VOLTAGE -> sparkMax.getAppliedOutput() * sparkMax.getBusVoltage();
        };
    }

    public SparkBase getDevice() {
        return sparkMax;
    }
}
