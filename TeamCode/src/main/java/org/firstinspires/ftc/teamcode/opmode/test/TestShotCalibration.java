package org.firstinspires.ftc.teamcode.opmode.test;

import com.acmerobotics.dashboard.config.Config;

/**
 * Editable shot-calibration values used by TestABMoveShooting.
 *
 * The initial team baseline is 1.8 m, 2200 flywheel RPM, and 150 degrees from the turret
 * encoder position captured at INIT. These values are provisional and must be tuned on-robot.
 * This helper never extrapolates beyond measured distances.
 */
@Config
public final class TestShotCalibration {
    /** Measured camera-to-tag ranges, in meters. Keep every array index aligned. */
    public static double[] DISTANCE_METERS = {1.8};

    /** Provisional baseline from the team: 2200 flywheel RPM at 1.8 m. */
    public static double[] FLYWHEEL_RPM = {2200.0};

    /** Provisional turret setpoint from encoder position captured at INIT, in degrees. */
    public static double[] TURRET_ANGLE_DEGREES = {150.0};

    /** Team confirmed 150 degrees is relative to the encoder position captured at INIT. */
    public static boolean TURRET_ANGLE_REFERENCE_CONFIRMED = true;

    /** Enable turret motion only after verifying the ticks-per-degree scale on the robot. */
    public static boolean TURRET_ENCODER_SCALE_CONFIRMED = false;

    /** Existing robot code assumes 56 ticks per flywheel revolution for velocity conversion. */
    public static boolean TICKS_PER_FLYWHEEL_REV_CONFIRMED = false;

    /** Allow the single-point baseline only close to its measured range; tune from test data. */
    public static double SINGLE_POINT_TOLERANCE_METERS = 0.10;

    private TestShotCalibration() {
        // Utility class: all values are provided by the Dashboard Config tab or source.
    }

    /** Returns RPM for an in-range distance, or NaN when the table is incomplete/out of range. */
    public static double rpmForDistance(double distanceMeters) {
        return interpolate(distanceMeters, FLYWHEEL_RPM, false);
    }

    /** Returns the calibrated turret setpoint, or NaN until its reference is confirmed. */
    public static double turretDegreesForDistance(double distanceMeters) {
        if (!TURRET_ANGLE_REFERENCE_CONFIRMED) {
            return Double.NaN;
        }
        return interpolate(distanceMeters, TURRET_ANGLE_DEGREES, true);
    }

    private static double interpolate(double distanceMeters, double[] values, boolean allowZero) {
        if (!Double.isFinite(distanceMeters) || distanceMeters <= 0.0
                || DISTANCE_METERS == null || values == null
                || DISTANCE_METERS.length == 0 || DISTANCE_METERS.length != values.length) {
            return Double.NaN;
        }

        int nearestIndex = -1;
        double nearestDelta = Double.POSITIVE_INFINITY;
        for (int i = 0; i < DISTANCE_METERS.length; i++) {
            double pointDistance = DISTANCE_METERS[i];
            double pointValue = values[i];
            if (!Double.isFinite(pointDistance) || pointDistance <= 0.0
                    || !Double.isFinite(pointValue) || (!allowZero && pointValue <= 0.0)) {
                return Double.NaN;
            }
            if (Math.abs(distanceMeters - pointDistance) < nearestDelta) {
                nearestDelta = Math.abs(distanceMeters - pointDistance);
                nearestIndex = i;
            }
        }

        // One measured point is useful only very close to that exact test distance.
        if (DISTANCE_METERS.length == 1) {
            return nearestDelta <= SINGLE_POINT_TOLERANCE_METERS ? values[nearestIndex] : Double.NaN;
        }

        // Require increasing distances so the interpolation is deterministic and auditable.
        for (int i = 1; i < DISTANCE_METERS.length; i++) {
            if (DISTANCE_METERS[i] <= DISTANCE_METERS[i - 1]) {
                return Double.NaN;
            }
        }
        if (distanceMeters < DISTANCE_METERS[0]
                || distanceMeters > DISTANCE_METERS[DISTANCE_METERS.length - 1]) {
            return Double.NaN;
        }

        for (int i = 0; i < DISTANCE_METERS.length - 1; i++) {
            double lowDistance = DISTANCE_METERS[i];
            double highDistance = DISTANCE_METERS[i + 1];
            if (distanceMeters <= highDistance) {
                double fraction = (distanceMeters - lowDistance) / (highDistance - lowDistance);
                return values[i] + fraction * (values[i + 1] - values[i]);
            }
        }
        return Double.NaN;
    }
}
