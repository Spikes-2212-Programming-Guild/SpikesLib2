package spikeslib.control;

import edu.wpi.first.math.controller.PIDController;

public record PIDSettings(double kP, double kI, double kD, double iZone) {

    public static PIDSettings EMPTY_PID_SETTINGS() {
        return new PIDSettings(0, 0, 0, 0);
    }

    public PIDSettings(double kP, double kD) {
        this(kP, 0, kD, 0);
    }

    public static PIDController buildController(PIDSettings pidSettings) {
        PIDController controller = new PIDController(pidSettings.kP, pidSettings.kI(), pidSettings.kD());
        controller.setIZone(pidSettings.iZone());
        return controller;
    }

    public static void updateControllerGains(PIDController pidController, PIDSettings pidSettings) {
        pidController.setPID(pidSettings.kP, pidSettings.kI, pidSettings.kD());
        pidController.setIZone(pidSettings.iZone());
    }
}
