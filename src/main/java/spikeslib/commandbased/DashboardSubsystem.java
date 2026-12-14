package spikeslib.commandbased;

import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import spikeslib.dashboard.Namespace;
import spikeslib.dashboard.RootNamespace;

/**
 * A {@link Subsystem} that includes a {@link Namespace}
 *
 * @author Yoel Perman Brilliant
 */
public abstract class DashboardSubsystem extends SubsystemBase {

    protected final Namespace namespace;
    protected final boolean updateNamespacePeriodically;

    public DashboardSubsystem(String namespaceName, boolean updateNamespacePeriodically) {
        this.namespace = new RootNamespace(namespaceName);
        this.updateNamespacePeriodically = updateNamespacePeriodically;
    }
    
    public DashboardSubsystem(String namespaceName) {
        this(namespaceName, true);
    }

    @Override
    public void periodic() {
        if (updateNamespacePeriodically) {
            namespace.update();
        }
    }
}
