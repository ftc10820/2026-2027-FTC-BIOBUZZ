package org.firstinspires.ftc.teamcode.opmode.test;

import com.acmerobotics.dashboard.config.Config;

/**
 * Field position definitions and deliberately-unset shooting-angle placeholders for calibration.
 * Tile names are identifiers only; all coordinates are inches in the centered FTC field frame.
 * Teammate-provided turret/shooting-angle data should be inserted into the matching fields below.
 */
@Config
public final class TestShotCalibration {
    /** Maximum distance from a defined center allowed when assigning a captured robot pose. */
    public static double POSITION_MATCH_TOLERANCE_INCHES = 12.0;

    /** Per-position angle placeholders. Replace only when the team's angle source is available. */
    public static double V1_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double W1_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double X1_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double Y1_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double V6_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double W6_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double X6_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE
    public static double Y6_SHOOTING_ANGLE_DEGREES = Double.NaN; // INSERT TEAM DATA HERE

    public static final class FieldPosition {
        public final String tile;
        public final double xInches;
        public final double yInches;

        private FieldPosition(String tile, double xInches, double yInches) {
            this.tile = tile;
            this.xInches = xInches;
            this.yInches = yInches;
        }
    }

    public static final class PositionMatch {
        public final FieldPosition position;
        public final double distanceInches;

        private PositionMatch(FieldPosition position, double distanceInches) {
            this.position = position;
            this.distanceInches = distanceInches;
        }
    }

    /** FTC field center positions. The labels are not numeric coordinates. */
    public static final FieldPosition[] POSITIONS = {
            new FieldPosition("V1", -60.0, -60.0),
            new FieldPosition("W1", -36.0, -60.0),
            new FieldPosition("X1", -12.0, -60.0),
            new FieldPosition("Y1", 12.0, -60.0),
            new FieldPosition("V6", -60.0, 60.0),
            new FieldPosition("W6", -36.0, 60.0),
            new FieldPosition("X6", -12.0, 60.0),
            new FieldPosition("Y6", 12.0, 60.0)
    };

    private TestShotCalibration() { }

    /** Assign to the nearest center, never by label arithmetic or a snapping pose correction. */
    public static PositionMatch nearestPosition(double xInches, double yInches) {
        if (!Double.isFinite(xInches) || !Double.isFinite(yInches)) {
            return null;
        }
        FieldPosition nearest = null;
        double nearestDistance = Double.POSITIVE_INFINITY;
        for (FieldPosition position : POSITIONS) {
            double distance = Math.hypot(xInches - position.xInches, yInches - position.yInches);
            if (distance < nearestDistance) {
                nearest = position;
                nearestDistance = distance;
            }
        }
        if (nearest == null || !Double.isFinite(POSITION_MATCH_TOLERANCE_INCHES)
                || POSITION_MATCH_TOLERANCE_INCHES < 0.0
                || nearestDistance > POSITION_MATCH_TOLERANCE_INCHES) {
            return null;
        }
        return new PositionMatch(nearest, nearestDistance);
    }

    /** Returns the teammate-provided per-position angle, or NaN while that data is pending. */
    public static double shootingAngleDegrees(String tile) {
        if ("V1".equals(tile)) return V1_SHOOTING_ANGLE_DEGREES;
        if ("W1".equals(tile)) return W1_SHOOTING_ANGLE_DEGREES;
        if ("X1".equals(tile)) return X1_SHOOTING_ANGLE_DEGREES;
        if ("Y1".equals(tile)) return Y1_SHOOTING_ANGLE_DEGREES;
        if ("V6".equals(tile)) return V6_SHOOTING_ANGLE_DEGREES;
        if ("W6".equals(tile)) return W6_SHOOTING_ANGLE_DEGREES;
        if ("X6".equals(tile)) return X6_SHOOTING_ANGLE_DEGREES;
        if ("Y6".equals(tile)) return Y6_SHOOTING_ANGLE_DEGREES;
        return Double.NaN;
    }
}
