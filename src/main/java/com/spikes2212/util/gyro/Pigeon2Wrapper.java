package com.spikes2212.util.gyro;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Pigeon2Configurator;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * A {@link Gyro} wrapper for a CTRE Phoenix 6 {@link Pigeon2}, supporting both real hardware
 * and desktop simulation via {@link Pigeon2SimState}.
 *
 * @see Gyro
 * @see Pigeon2
 *
 * @author Adi Yekutiel
 */
public class Pigeon2Wrapper implements Gyro {

    private static final String DEFAULT_CANBUS_NAME = "";
    private static final double ZERO_DEGREES = 0.0;

    protected final Pigeon2 pigeon;

    /**
     * Constructs a {@link Pigeon2Wrapper} on the given {@link CANBus}.
     *
     * @param deviceId the Pigeon 2 CAN ID
     * @param canbus   the {@link CANBus} the Pigeon 2 is connected to
     */
    public Pigeon2Wrapper(int deviceId, CANBus canbus) {
        this.pigeon = new Pigeon2(deviceId, canbus);
    }

    /**
     * Constructs a {@link Pigeon2Wrapper} on the named CAN bus.
     *
     * @param deviceId the Pigeon 2 CAN ID
     * @param canbus   the CAN bus name
     */
    public Pigeon2Wrapper(int deviceId, String canbus) {
        this(deviceId, new CANBus(canbus));
    }

    /**
     * Constructs a {@link Pigeon2Wrapper} on the default CAN bus.
     *
     * @param deviceId the Pigeon 2 CAN ID
     */
    public Pigeon2Wrapper(int deviceId) {
        this(deviceId, new CANBus(DEFAULT_CANBUS_NAME));
    }

    /**
     * Resets the Pigeon 2 yaw to zero.
     */
    @Override
    public void reset() {
        pigeon.reset();
    }

    /**
     * Sets the Pigeon 2 yaw to the specified angle in degrees.
     *
     * @param yaw the target yaw in degrees
     */
    @Override
    public void calibrate(double yaw) {
        setYaw(yaw);
    }

    /**
     * Resets the Pigeon 2 yaw to zero degrees.
     */
    @Override
    public void calibrate() {
        calibrate(ZERO_DEGREES);
    }

    /**
     * Returns the Pigeon 2 roll angle in degrees.
     *
     * @return roll in degrees
     */
    @Override
    public double getX() {
        return getRoll();
    }

    /**
     * Returns the Pigeon 2 pitch angle in degrees.
     *
     * @return pitch in degrees
     */
    @Override
    public double getY() {
        return getPitch();
    }

    /**
     * Returns the Pigeon 2 yaw angle in degrees.
     *
     * @return yaw in degrees
     */
    @Override
    public double getZ() {
        return getYaw();
    }

    /**
     * Returns the Pigeon 2 roll angle in degrees.
     *
     * @return roll in degrees
     */
    public double getRoll() {
        return pigeon.getRoll().getValueAsDouble();
    }

    /**
     * Returns the Pigeon 2 pitch angle in degrees.
     *
     * @return pitch in degrees
     */
    public double getPitch() {
        return pigeon.getPitch().getValueAsDouble();
    }

    /**
     * Returns the Pigeon 2 yaw angle in degrees.
     *
     * @return yaw in degrees
     */
    @Override
    public double getYaw() {
        return pigeon.getYaw().getValueAsDouble();
    }

    /**
     * Sets the Pigeon 2 yaw angle in degrees.
     *
     * @param yaw the new yaw in degrees
     */
    @Override
    public void setYaw(double yaw) {
        pigeon.setYaw(yaw);
    }

    /**
     * Returns the current yaw as a {@link Rotation2d}.
     *
     * @return the robot heading
     */
    @Override
    public Rotation2d getRotation2d() {
        return pigeon.getRotation2d();
    }

    /**
     * Applies a full {@link Pigeon2Configuration} to the sensor.
     *
     * @param configuration the configuration to apply
     */
    public void applyConfiguration(Pigeon2Configuration configuration) {
        pigeon.getConfigurator().apply(configuration);
    }

    /**
     * Restores factory default settings on the Pigeon 2.
     */
    public void restoreFactoryDefaults() {
        pigeon.getConfigurator().apply(new Pigeon2Configuration());
    }

    /**
     * Returns the underlying {@link Pigeon2Configurator} for advanced settings.
     *
     * @return the configurator instance
     */
    public Pigeon2Configurator getConfigurator() {
        return pigeon.getConfigurator();
    }

    /**
     * Returns the CTRE {@link Pigeon2SimState} for driving this gyro in desktop simulation.
     *
     * @return the simulation state handle
     */
    public Pigeon2SimState getSimState() {
        return pigeon.getSimState();
    }

    /**
     * Returns the underlying Phoenix 6 {@link Pigeon2} hardware object.
     *
     * @return the wrapped {@link Pigeon2}
     */
    public Pigeon2 getDevice() {
        return pigeon;
    }
}
