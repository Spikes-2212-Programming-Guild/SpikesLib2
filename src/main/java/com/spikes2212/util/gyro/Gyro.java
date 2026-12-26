package com.spikes2212.util.gyro;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * A gyroscope sensor that measures orientation across three axes.
 *
 * @author Adi Yekutiel
 */
public interface Gyro {

    /**
     * Resets the gyro yaw to zero.
     */
    void reset();

    /**
     * Calibrates or sets the gyro to the given yaw angle in degrees.
     *
     * @param yaw the target yaw in degrees
     */
    void calibrate(double yaw);

    /**
     * Calibrates the gyro to zero degrees.
     */
    void calibrate();

    /**
     * Returns rotation around the X axis (roll) in degrees.
     *
     * @return roll in degrees
     */
    double getX();

    /**
     * Returns rotation around the Y axis (pitch) in degrees.
     *
     * @return pitch in degrees
     */
    double getY();

    /**
     * Returns rotation around the Z axis (yaw) in degrees.
     *
     * @return yaw in degrees
     */
    double getZ();

    /**
     * Returns the current yaw angle in degrees.
     *
     * @return yaw in degrees
     */
    double getYaw();

    /**
     * Sets the current yaw angle in degrees.
     *
     * @param yaw the new yaw in degrees
     */
    void setYaw(double yaw);

    /**
     * Returns the current yaw as a {@link Rotation2d}.
     *
     * @return the heading as a {@link Rotation2d}
     */
    default Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getYaw());
    }
}
