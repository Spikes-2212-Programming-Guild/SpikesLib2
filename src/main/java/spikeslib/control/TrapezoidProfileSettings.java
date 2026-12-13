package spikeslib.control;

/**
 * The S curve of the acceleration phase. The scale and units change depending on the motor controller.
 */
public record TrapezoidProfileSettings(double maxAcceleration, double maxVelocity, double curve) {

    public static TrapezoidProfileSettings EMPTY_TRAPEZOID_PROFILE_SETTINGS =
            new TrapezoidProfileSettings(0, 0, 0);
}
