
package spikeslib.dashboard;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.struct.Struct;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import spikeslib.control.ClosedLoopSettings;
import spikeslib.control.FFSettings;
import spikeslib.control.PIDSettings;
import spikeslib.control.TrapezoidProfileSettings;

import java.util.function.Supplier;

public interface Namespace {

    default ChildNamespace addChild(String name) {
        return new ChildNamespace(name, this);
    }

    String getName();

    Supplier<Boolean> addTunableBoolean(String name, boolean initialValue);

    Supplier<Double> addTunableDouble(String name, double initialValue);

    Supplier<Long> addTunableLong(String name, long initialValue);

    Supplier<String> addTunableString(String name, String initialValue);

    Supplier<double[]> addTunableDoubleArray(String name, double[] initialValue);

    Supplier<boolean[]> addTunableBooleanArray(String name, boolean[] initialValue);

    Supplier<long[]> addTunableLongArray(String name, long[] initialValue);

    Supplier<String[]> addTunableStringArray(String name, String[] initialValue);

    <T> Supplier<T> addTunableStruct(String name, Struct<T> struct, T initialValue);

    <T> Supplier<T[]> addTunableStructArray(String name, Struct<T> struct, T[] initialValue);

    void publishSendable(String name, Sendable sendable);

    default void publishCommand(String name, Command command, boolean runOnDisable) {
        publishSendable(name, command.ignoringDisable(runOnDisable));
    }

    default void publishCommand(String name, Command command) {
        publishCommand(name, command, false);
    }

    default void publishRunnable(String name, Runnable runnable) {
        publishCommand(name, new InstantCommand(runnable));
    }

    void publishBoolean(String name, Supplier<Boolean> value);

    void publishString(String name, Supplier<String> value);

    void publishLong(String name, Supplier<Long> value);

    void publishDouble(String name, Supplier<Double> value);

    Sendable getSendable(String name);

    String getString(String name, String defaultValue);

    default String getString(String name) {
        return getString(name, "");
    }

    double getDouble(String name, double defaultValue);

    default double getDouble(String name) {
        return getDouble(name, 0);
    }

    long getLong(String name, long defaultValue);

    default long getLong(String name) {
        return getLong(name, 0);
    }

    boolean getBoolean(String name, boolean defaultValue);

    default boolean getBoolean(String name) {
        return getBoolean(name, false);
    }

    default Supplier<ClosedLoopSettings> addClosedLoopNamespace(String name, ClosedLoopSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<PIDSettings> pidSettings = child.addPIDNamespace(name + " pid", initialSettings.pidSettings());
        Supplier<FFSettings> ffSettings = child.addFFNamespace(name + " ff", initialSettings.ffSettings());
        Supplier<TrapezoidProfileSettings> profileSettings = child.addTrapezoidNamespace(
                name + " profile", initialSettings.profileSettings());
        Supplier<Double> tolerance = child.addTunableDouble(name + " tolerance", 0);
        Supplier<Double> waitTime = child.addTunableDouble(name + " wait time", 0);

        return () -> new ClosedLoopSettings(pidSettings.get(), ffSettings.get(), profileSettings.get(),
                tolerance.get(), waitTime.get());
    }

    default Supplier<PIDSettings> addPIDNamespace(String name, PIDSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> kP = child.addTunableDouble(name + " kP", initialSettings.kP());
        Supplier<Double> kI = child.addTunableDouble(name + " kI", initialSettings.kI());
        Supplier<Double> kD = child.addTunableDouble(name + " kD", initialSettings.kD());
        Supplier<Double> iZone = child.addTunableDouble(name + " i zone", initialSettings.iZone());
        return () -> new PIDSettings(kP.get(), kI.get(), kD.get(), iZone.get());
    }

    default Supplier<FFSettings> addFFNamespace(String name, FFSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> kS = child.addTunableDouble(name + " kS", initialSettings.kS());
        Supplier<Double> kV = child.addTunableDouble(name + " kV", initialSettings.kV());
        Supplier<Double> kA = child.addTunableDouble(name + " kA", initialSettings.kA());
        Supplier<Double> kG = child.addTunableDouble(name + " kG", initialSettings.kG());
        return () -> new FFSettings(kS.get(), kV.get(), kA.get(), kG.get(), initialSettings.controlMode());
    }

    default Supplier<TrapezoidProfileSettings> addTrapezoidNamespace(String name, TrapezoidProfileSettings initialSettings) {
        ChildNamespace child = addChild(name);
        Supplier<Double> maxAcceleration = child.addTunableDouble(
                name + " max acceleration", initialSettings.maxAcceleration());
        Supplier<Double> maxVelocity = child.addTunableDouble(
                name + " max velocity", initialSettings.maxVelocity());
        Supplier<Double> curve = child.addTunableDouble(name + " curve", initialSettings.curve());
        return () -> new TrapezoidProfileSettings(maxAcceleration.get(), maxVelocity.get(), curve.get());
    }

    void update();
}
