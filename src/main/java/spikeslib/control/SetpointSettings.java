package spikeslib.control;

public record SetpointSettings(double tolerance, double waitTime) {

    public static SetpointSettings EMPTY_SETPOINT_SETTINGS = new SetpointSettings(0, 0);

}
