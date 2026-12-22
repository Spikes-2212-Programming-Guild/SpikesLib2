
package spikeslib.commandbased;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class TelemetryCommand extends Command {

    protected final String commandName;

    private double startTime;

    public TelemetryCommand(String commandName) {
        this.commandName = commandName;
    }

    @Override
    public void initialize() {
        startTime = Timer.getFPGATimestamp();
        log("started");
    }

    @Override
    public void end(boolean interrupted) {
        double duration = Timer.getFPGATimestamp() - startTime;
        log(String.format("ended (%s, %.3fs)", interrupted ? "interrupted" : "completed", duration));
    }

    protected void log(String message) {
        DataLogManager.log(String.format("[Command] %s/%s %s", getSubsystem(), commandName, message));
    }
}
