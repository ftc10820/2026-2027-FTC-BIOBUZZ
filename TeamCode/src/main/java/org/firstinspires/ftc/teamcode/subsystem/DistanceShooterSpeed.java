package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Picks the flywheel RPM from the smoothed Limelight camera-to-hive-tag distance.
 *
 * The table is filled in between its rows. Past either end it keeps changing at that end's slope
 * (BELOW_TABLE_RPM_PER_M, ABOVE_TABLE_RPM_PER_M) for at most MAX_EXTRAPOLATION_M, then holds. When
 * the tag drops out of view it keeps using the last distance it saw.
 *
 * Call update() once per loop, then getRpm(). The public static values can be changed live
 * from FTC Dashboard under "DistanceShooterSpeed".
 */
@Config
public class DistanceShooterSpeed {
    // Camera-to-tag distance (m) and the flywheel RPM to shoot at from there. Measured at about
    // 10-11 V, then raised 100 RPM each because shots were landing short, then lowered 50 RPM each because
    // they overshot (was 1650, 1700, 1750, 1750, 1750, 1800). Keep the distances in increasing order.
    // Only 1.30 to 1.55 m were measured. The rows from 1.60 m to 2.50 m are NOT measured: they rise
    // 300 RPM per m from 1750 at 1.55 m. That is half the measured rows' overall slope (600 RPM per m, from
    // 1600 at 1.30 m to 1750 at 1.55 m), close to the measured 1.40 to 1.55 m trend. They were at 600 RPM per m
    // (1780, 1840, 1900, 1960, 2020, 2080, 2140, 2200, 2260, 2320) and overshot. Replace them with measured
    // values as you test.
    private static final double[] DISTANCES_M = {1.30, 1.35, 1.40, 1.45, 1.50, 1.55,
            1.60, 1.70, 1.80, 1.90, 2.00, 2.10, 2.20, 2.30, 2.40, 2.50};
    private static final double[] TABLE_RPM = {1600, 1650, 1700, 1700, 1700, 1750,
            1765, 1795, 1825, 1855, 1885, 1915, 1945, 1975, 2005, 2035};
    // The measured part of the table (see above).
    private static final double FIRST_MEASURED_M = 1.30;
    private static final double LAST_MEASURED_M = 1.55;

    // Past the ends of the table the RPM keeps changing at these rates (RPM per m). Below it: the measured
    // rows' overall slope. Above it: the slope of the estimated rows.
    private static final double BELOW_TABLE_RPM_PER_M = 600.0;
    private static final double ABOVE_TABLE_RPM_PER_M = 300.0;
    // How far past the ends of the table to keep following those slopes.
    public static double MAX_EXTRAPOLATION_M = 0.15;

    // Smooth camera noise before looking up the target RPM.
    public static double DISTANCE_SMOOTHING_S = 0.15;
    // A tag that comes back after this long out of view starts the smoothing fresh.
    public static double TAG_REACQUIRE_S = 0.5;
    // The RPM only changes when the new value is at least this far from the current one.
    public static double RPM_HYSTERESIS = 10.0;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private double smoothedDistance = Double.NaN;
    private double outputRpm = Double.NaN;
    private boolean tagVisible;

    /**
     * @param distanceMeters camera-to-tag distance this loop, or NaN when no hive tag is in view
     */
    public void update(double distanceMeters) {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        tagVisible = Double.isFinite(distanceMeters) && distanceMeters > 0.0;
        if (tagVisible) {
            if (Double.isNaN(smoothedDistance) || sinceTagSeen.seconds() > TAG_REACQUIRE_S) {
                smoothedDistance = distanceMeters;
            } else {
                smoothedDistance = smooth(smoothedDistance, distanceMeters, dt, DISTANCE_SMOOTHING_S);
            }
            sinceTagSeen.reset();
        }

        if (hasDistance()) {
            double rpm = tableRpm(smoothedDistance);
            if (Double.isNaN(outputRpm) || Math.abs(rpm - outputRpm) >= RPM_HYSTERESIS) {
                outputRpm = rpm;
            }
        }
    }

    /** The RPM to shoot at, or fallbackRpm if the hive tag has not been seen yet. */
    public double getRpm(double fallbackRpm) {
        return Double.isNaN(outputRpm) ? fallbackRpm : Math.round(outputRpm);
    }

    /** True once a hive tag has been seen. */
    public boolean hasDistance() {
        return !Double.isNaN(smoothedDistance);
    }

    /** True when a hive tag was in view on the last update(). */
    public boolean isTagVisible() {
        return tagVisible;
    }

    public double getDistanceMeters() {
        return smoothedDistance;
    }

    /** True when the distance is outside the measured rows, so the RPM is an estimate. */
    public boolean isOutsideMeasured() {
        return hasDistance() && (smoothedDistance < FIRST_MEASURED_M || smoothedDistance > LAST_MEASURED_M);
    }

    static double tableRpm(double distance) {
        int last = DISTANCES_M.length - 1;
        if (distance <= DISTANCES_M[0]) {
            return TABLE_RPM[0]
                    - BELOW_TABLE_RPM_PER_M * Math.min(DISTANCES_M[0] - distance, MAX_EXTRAPOLATION_M);
        }
        if (distance >= DISTANCES_M[last]) {
            return TABLE_RPM[last]
                    + ABOVE_TABLE_RPM_PER_M * Math.min(distance - DISTANCES_M[last], MAX_EXTRAPOLATION_M);
        }
        for (int i = 1; i <= last; i++) {
            if (distance <= DISTANCES_M[i]) {
                double fraction = (distance - DISTANCES_M[i - 1]) / (DISTANCES_M[i] - DISTANCES_M[i - 1]);
                return TABLE_RPM[i - 1] + fraction * (TABLE_RPM[i] - TABLE_RPM[i - 1]);
            }
        }
        return TABLE_RPM[last];
    }

    private static double smooth(double current, double target, double dt, double timeConstant) {
        if (timeConstant <= 0.0 || dt <= 0.0) {
            return dt <= 0.0 ? current : target;
        }
        // Long gaps between loops jump most of the way; normal loops move a small step.
        double alpha = dt / (timeConstant + dt);
        return current + alpha * (target - current);
    }
}
