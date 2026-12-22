
package spikeslib.dashboard;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.struct.Struct;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import spikeslib.control.*;

import java.util.function.Supplier;

/**
 * A network table wrapper for organizing tunable and published values.
 * <p>
 * Tunable values can be modified from the dashboard and accessed in code using suppliers.
 * </p>
 * Published values are set from the code and displayed on the dashboard using suppliers.
 */
public interface Namespace {

    default ChildNamespace addChild(String name) {
        return new ChildNamespace(name, this);
    }

    String getName();

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<Boolean> addTunableBoolean(String name, boolean initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<Double> addTunableDouble(String name, double initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<Long> addTunableLong(String name, long initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<String> addTunableString(String name, String initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<double[]> addTunableDoubleArray(String name, double[] initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<boolean[]> addTunableBooleanArray(String name, boolean[] initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<long[]> addTunableLongArray(String name, long[] initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    Supplier<String[]> addTunableStringArray(String name, String[] initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    <T> Supplier<T> addTunableStruct(String name, Struct<T> struct, T initialValue);

    /**
     * Adds a tunable value that can be modified from the dashboard.
     *
     * @return a supplier of the latest value
     */
    <T> Supplier<T[]> addTunableStructArray(String name, Struct<T> struct, T[] initialValue);

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    void publishSendable(String name, Sendable sendable);

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    default void publishCommand(String name, Command command, boolean runOnDisable) {
        publishSendable(name, command.ignoringDisable(runOnDisable));
    }

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    default void publishCommand(String name, Command command) {
        publishCommand(name, command, false);
    }

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    default void publishRunnable(String name, Runnable runnable) {
        publishCommand(name, new InstantCommand(runnable));
    }

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    void publishBoolean(String name, Supplier<Boolean> value);

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    void publishString(String name, Supplier<String> value);

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    void publishLong(String name, Supplier<Long> value);

    /**
     * Publishes a value to the dashboard using a supplier.
     */
    void publishDouble(String name, Supplier<Double> value);

    /**
     * @return the sendable associated with the given name
     */
    Sendable getSendable(String name);

    /**
     * Gets a string value, returning the default if unavailable.
     */
    String getString(String name, String defaultValue);

    /**
     * Gets a string value, defaulting to an empty string.
     */
    default String getString(String name) {
        return getString(name, "");
    }

    /**
     * Gets a double value, returning the default if unavailable.
     */
    double getDouble(String name, double defaultValue);

    /**
     * Gets a double value, defaulting to zero.
     */
    default double getDouble(String name) {
        return getDouble(name, 0);
    }

    /**
     * Gets a long value, returning the default if unavailable.
     */
    long getLong(String name, long defaultValue);

    /**
     * Gets a long value, defaulting to zero.
     */
    default long getLong(String name) {
        return getLong(name, 0);
    }

    /**
     * Gets a boolean value, returning the default if unavailable.
     */
    boolean getBoolean(String name, boolean defaultValue);

    /**
     * Gets a boolean value, defaulting to false.
     */
    default boolean getBoolean(String name) {
        return getBoolean(name, false);
    }

    /**
     * Creates a child namespace containing tunable PID settings.
     *
     * @return a supplier of the current settings
     */
    default Supplier<PIDSettings> addPIDNamespace(String name, PIDSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> kP = child.addTunableDouble(name + " kP", initialSettings.kP());
        Supplier<Double> kI = child.addTunableDouble(name + " kI", initialSettings.kI());
        Supplier<Double> kD = child.addTunableDouble(name + " kD", initialSettings.kD());
        Supplier<Double> iZone = child.addTunableDouble(name + " i zone", initialSettings.iZone());
        return () -> new PIDSettings(kP.get(), kI.get(), kD.get(), iZone.get());
    }

    /**
     * Creates a child namespace containing tunable FF settings.
     *
     * @return a supplier of the current settings
     */
    default Supplier<FFSettings> addFFNamespace(String name, FFSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> kS = child.addTunableDouble(name + " kS", initialSettings.kS());
        Supplier<Double> kV = child.addTunableDouble(name + " kV", initialSettings.kV());
        Supplier<Double> kA = child.addTunableDouble(name + " kA", initialSettings.kA());
        Supplier<Double> kG = child.addTunableDouble(name + " kG", initialSettings.kG());
        return () -> new FFSettings(kS.get(), kV.get(), kA.get(), kG.get(), initialSettings.controlMode());
    }

    /**
     * Creates a child namespace containing tunable Trapezoid settings.
     *
     * @return a supplier of the current settings
     */
    default Supplier<TrapezoidProfileSettings> addTrapezoidNamespace(String name, TrapezoidProfileSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> maxAcceleration = child.addTunableDouble(
                name + " max acceleration", initialSettings.maxAcceleration());
        Supplier<Double> maxVelocity = child.addTunableDouble(
                name + " max velocity", initialSettings.maxVelocity());
        Supplier<Double> curve = child.addTunableDouble(name + " curve", initialSettings.curve());
        return () -> new TrapezoidProfileSettings(maxAcceleration.get(), maxVelocity.get(), curve.get());
    }

    /**
     * Creates a child namespace containing tunable Setpoint settings.
     *
     * @return a supplier of the current settings
     */
    default Supplier<SetpointSettings> addSetpointNamespace(String name, SetpointSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> tolerance = child.addTunableDouble(
                name + " tolerance", initialSettings.tolerance());
        Supplier<Double> waitTime = child.addTunableDouble(
                name + " wait time", initialSettings.waitTime());
        return () -> new SetpointSettings(tolerance.get(), waitTime.get());
    }

    /**
     * Creates a child namespace containing tunable Closed Loop Settings.
     *
     * @return a supplier of the current settings
     */
    default Supplier<ClosedLoopSettings> addClosedLoopNamespace(ClosedLoopSettings initialSettings) {
        Supplier<PIDSettings> pidSettings = addPIDNamespace("pid", initialSettings.pidSettings());
        Supplier<FFSettings> ffSettings = addFFNamespace("ff", initialSettings.ffSettings());
        Supplier<SetpointSettings> setpointSettings = addSetpointNamespace("setpoint settings",
                initialSettings.setpointSettings());
        return () -> new ClosedLoopSettings(pidSettings.get(), ffSettings.get(), setpointSettings.get());
    }

    /**
     * Updates the namespace, synchronizing tunable and published values.
     */
    void update();
}
