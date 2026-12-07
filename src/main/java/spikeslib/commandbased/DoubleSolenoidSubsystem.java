package spikeslib.commandbased;

import spikeslib.dashboard.Namespace;
import spikeslib.dashboard.RootNamespace;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * A {@link Subsystem} that controls a double solenoid.
 *
 * @author Camellia Lami
 * @see DashboardSubsystem
 */
public class DoubleSolenoidSubsystem extends DashboardSubsystem {

    private final DoubleSolenoid doubleSolenoid;
    private final boolean inverted;

    public DoubleSolenoidSubsystem(Namespace namespace, DoubleSolenoid doubleSolenoid, boolean inverted) {
        super(namespace);
        this.doubleSolenoid = doubleSolenoid;
        this.inverted = inverted;
    }

    public DoubleSolenoidSubsystem(String namespaceName, DoubleSolenoid doubleSolenoid, boolean inverted) {
        this(new RootNamespace(namespaceName), doubleSolenoid, inverted);
    }

    /**
     * Opens the double solenoid.
     *
     * @return an {@link InstantCommand} that opens the solenoid
     */
    public InstantCommand openCommand() {
        if (inverted) {
            return new InstantCommand(() -> doubleSolenoid.set(DoubleSolenoid.Value.kForward), this);
        }
        return new InstantCommand(() -> doubleSolenoid.set(DoubleSolenoid.Value.kReverse), this);
    }

    /**
     * Closes the double solenoid.
     *
     * @return an {@link InstantCommand} that closes the solenoid
     */
    public InstantCommand closeCommand() {
        if (inverted) {
            return new InstantCommand(() -> doubleSolenoid.set(DoubleSolenoid.Value.kReverse), this);
        }
        return new InstantCommand(() -> doubleSolenoid.set(DoubleSolenoid.Value.kForward), this);
    }
}
