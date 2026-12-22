package spikeslib.controllers;

import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;

public class PSControllerWrapper extends CommandPS4Controller {

    public PSControllerWrapper(int port) {
        super(port);
    }
}
