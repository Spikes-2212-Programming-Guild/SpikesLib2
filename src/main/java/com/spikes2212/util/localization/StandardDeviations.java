package com.spikes2212.util.localization;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

/**
 * Represents X, Y (meters) and rotation (radians) standard deviations for pose estimation.
 */
public record StandardDeviations(double translationX, double translationY, double rotation) {

    public static final double IGNORE_ROTATION = 9_999_999.0;

    public static final StandardDeviations DEFAULT_STATE_STD_DEVS = new StandardDeviations(0.1, 0.1, 0.1);
    public static final StandardDeviations DEFAULT_VISION_STD_DEVS = new StandardDeviations(0.9, 0.9, 0.9);

    public static StandardDeviations of(double translationXY, double rotation) {
        return new StandardDeviations(translationXY, translationXY, rotation);
    }

    /**
     * Creates standard deviations for MegaTag2 estimates, ignoring vision rotation so it does not
     * fight the robot's gyro.
     */
    public static StandardDeviations forMegaTag2(double translationXY) {
        return new StandardDeviations(translationXY, translationXY, IGNORE_ROTATION);
    }

    public Matrix<N3, N1> toMatrix() {
        return VecBuilder.fill(translationX, translationY, rotation);
    }
}
