package org.firstinspires.ftc.teamcode.opmode.test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Field tile references for the manual A/B calibration OpMode. Coordinates and tolerance are in
 * inches; classification reports the nearest center without changing the measured pose. Turret
 * angle comes from the teammate's magnet-zeroed tracking encoder and is recorded per shot.
 */
public final class TestShotCalibration {
    public static final double DEFAULT_TILE_TOLERANCE_INCHES = 12.0;

    public static final class TileCenter {
        public final String label;
        public final double xInches;
        public final double yInches;

        private TileCenter(String label, double xInches, double yInches) {
            this.label = label;
            this.xInches = xInches;
            this.yInches = yInches;
        }
    }

    public static final List<TileCenter> TILE_CENTERS = Collections.unmodifiableList(Arrays.asList(
            new TileCenter("V1", -60.0, -60.0),
            new TileCenter("W1", -36.0, -60.0),
            new TileCenter("X1", -12.0, -60.0),
            new TileCenter("Y1", 12.0, -60.0),
            new TileCenter("V6", -60.0, 60.0),
            new TileCenter("W6", -36.0, 60.0),
            new TileCenter("X6", -12.0, 60.0),
            new TileCenter("Y6", 12.0, 60.0)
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
