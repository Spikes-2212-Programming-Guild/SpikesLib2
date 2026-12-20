package spikeslib.controllers;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class XboxControllerWrapper extends CommandXboxController {

    protected final XboxController xbox;

    public XboxControllerWrapper(int port) {
        super(port);
        xbox = new XboxController(port);
        if (!isXboxController(port)) {
            DriverStation.reportError("Joystick type is not an Xbox Controller", false);
        }
    }

    public static boolean isXboxController(int port) {
        return DriverStation.getJoystickIsXbox(port);
    }
}
