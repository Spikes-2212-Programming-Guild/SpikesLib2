package spikeslib.control;

public record ClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings,
                                 TrapezoidProfileSettings profileSettings,
                                 double tolerance, double waitTime) {

    public ClosedLoopSettings(PIDSettings pidSettings, FFSettings ffSettings, double tolerance, double waitTime) {
        this(pidSettings, ffSettings, TrapezoidProfileSettings.EMPTY_TRAPEZOID_PROFILE_SETTINGS, tolerance, waitTime);
    }
}
