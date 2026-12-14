package spikeslib.commandbased;

import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * A {@link Subsystem} that controls a double solenoid.
 *
 * @author Camellia Lami
 * @see DashboardSubsystem
 */
@Deprecated(since = "2024", forRemoval = false)
public class DoubleSolenoidSubsystem extends DashboardSubsystem {

    private final DoubleSolenoid doubleSolenoid;
    private final boolean inverted;

    public DoubleSolenoidSubsystem(String namespaceName, DoubleSolenoid doubleSolenoid, boolean inverted) {
        super(namespaceName);
        this.doubleSolenoid = doubleSolenoid;
        this.inverted = inverted;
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
