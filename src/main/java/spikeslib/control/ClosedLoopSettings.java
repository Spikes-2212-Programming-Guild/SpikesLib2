package spikeslib.control;

public record ClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings,
                                 SetpointSettings setpointSettings) {
}
