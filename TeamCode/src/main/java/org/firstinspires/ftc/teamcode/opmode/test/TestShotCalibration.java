package org.firstinspires.ftc.teamcode.opmode.test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Field tile references and measured shot-trial values for the manual A/B calibration OpMode.
 * Coordinates and tolerance are in inches; classification reports the nearest center without
 * changing the measured pose. Populate the angle constants with team-measured data only.
 */
public final class TestShotCalibration {
    public static final double DEFAULT_TILE_TOLERANCE_INCHES = 12.0;

    // Team-owned launch-angle data intentionally remains unset until measured on the robot.
    public static final double V1_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double W1_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double X1_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double Y1_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double V6_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double W6_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double X6_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static final double Y6_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE

    public static final class TileCenter {
        public final String label;
        public final double xInches;
        public final double yInches;
        public final double angleDegrees;

        private TileCenter(String label, double xInches, double yInches, double angleDegrees) {
            this.label = label;
            this.xInches = xInches;
            this.yInches = yInches;
            this.angleDegrees = angleDegrees;
        }
    }

    public static final List<TileCenter> TILE_CENTERS = Collections.unmodifiableList(Arrays.asList(
            new TileCenter("V1", -60.0, -60.0, V1_ANGLE_DEGREES),
            new TileCenter("W1", -36.0, -60.0, W1_ANGLE_DEGREES),
            new TileCenter("X1", -12.0, -60.0, X1_ANGLE_DEGREES),
            new TileCenter("Y1", 12.0, -60.0, Y1_ANGLE_DEGREES),
            new TileCenter("V6", -60.0, 60.0, V6_ANGLE_DEGREES),
            new TileCenter("W6", -36.0, 60.0, W6_ANGLE_DEGREES),
            new TileCenter("X6", -12.0, 60.0, X6_ANGLE_DEGREES),
            new TileCenter("Y6", 12.0, 60.0, Y6_ANGLE_DEGREES)
    ));

    private TestShotCalibration() { }

    /** Returns the closest tile only when it lies within the supplied center tolerance. */
    public static TileCenter nearestTile(double xInches, double yInches, double toleranceInches) {
        if (!Double.isFinite(xInches) || !Double.isFinite(yInches)
                || !Double.isFinite(toleranceInches) || toleranceInches < 0.0) {
            return null;
        }
        TileCenter nearest = null;
        double nearestDistance = Double.POSITIVE_INFINITY;
        for (TileCenter center : TILE_CENTERS) {
            double distance = Math.hypot(xInches - center.xInches, yInches - center.yInches);
            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearest = center;
            }
        }
        return nearestDistance <= toleranceInches ? nearest : null;
    }
}
