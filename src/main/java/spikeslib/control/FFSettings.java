package spikeslib.control;

public record FFSettings(double kS, double kV, double kA, double kG, FFController.ControlMode controlMode) {

    public static FFSettings EMPTY_FF_SETTINGS =
            new FFSettings(0, 0, 0, FFController.ControlMode.LINEAR_POSITION);

    public FFSettings(double kS, double kV, double kA, FFController.ControlMode controlMode) {
        this(kS, kV, kA, 0.0, controlMode);
    }
}
