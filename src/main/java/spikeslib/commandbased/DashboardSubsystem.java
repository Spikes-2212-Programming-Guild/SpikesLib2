package spikeslib.commandbased;

import spikeslib.dashboard.Namespace;
import spikeslib.dashboard.RootNamespace;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * A {@link Subsystem} that includes a {@link Namespace}
 *
 * @author Yoel Perman Brilliant
 */
public abstract class DashboardSubsystem extends SubsystemBase {

    protected final Namespace namespace;

    public DashboardSubsystem(Namespace namespace) {
        this.namespace = namespace;
    }

    public DashboardSubsystem(String namespaceName) {
        this(new RootNamespace(namespaceName));
    }

    @Override
    public void periodic() {
        namespace.update();
    }

    /**
     * Should be used inside a constructor to get the name of the class of the object that is being created.
     * The method achieves that by finding the earliest constructor in the method call stack.
     *
     * @param defaultName default return value in case the method, for any reason, does not find a constructor.
     * @return name of the class
     */
    protected static String getClassName(String defaultName) {
        List<StackTraceElement> elements = Arrays.asList(Thread.currentThread().getStackTrace());
        Collections.reverse(elements);
        for (StackTraceElement element : elements) {
            if (element.toString().contains(".<init>"))
                return element.getClassName();
        }
        return defaultName;
    }
}
