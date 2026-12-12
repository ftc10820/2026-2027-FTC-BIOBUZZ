package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Picks the flywheel RPM from the Limelight camera-to-hive-tag distance and the battery voltage.
 *
 * RPM = table RPM at the (smoothed) distance + RPM_PER_VOLT * (battery - CALIBRATION_VOLTAGE)
 *
 * The table is filled in between measured points. Past either end it keeps following the
 * table's overall slope for at most MAX_EXTRAPOLATION_M, then holds. When the tag drops out
 * of view it keeps using the last distance it saw.
 *
 * Call update() once per loop, then getRpm(). The public static values can be changed live
 * from FTC Dashboard under "DistanceShooterSpeed".
 */
@Config
public class DistanceShooterSpeed {
    // Camera-to-tag distance (m) and the flywheel RPM to shoot at from there. Measured at about
    // 10-11 V, then raised 100 RPM each because shots were landing short, then lowered 50 RPM each because
    // they overshot (was 1650, 1700, 1750, 1750, 1750, 1800). Keep the distances in increasing order.
    // Only 1.30 to 1.55 m were measured. The rows from 1.60 m to 2.50 m are NOT measured: they extend the
    // measured rows' overall slope (600 RPM per m, from 1600 at 1.30 m to 1750 at 1.55 m). Replace them with
    // measured values as you test.
    private static final double[] DISTANCES_M = {1.30, 1.35, 1.40, 1.45, 1.50, 1.55,
            1.60, 1.70, 1.80, 1.90, 2.00, 2.10, 2.20, 2.30, 2.40, 2.50};
    private static final double[] TABLE_RPM = {1600, 1650, 1700, 1700, 1700, 1750,
            1780, 1840, 1900, 1960, 2020, 2080, 2140, 2200, 2260, 2320};
    // The measured part of the table (see above).
    private static final double FIRST_MEASURED_M = 1.30;
    private static final double LAST_MEASURED_M = 1.55;

    // Battery voltage the table was measured at.
    public static double CALIBRATION_VOLTAGE = 10.5;
    // RPM added for each volt above CALIBRATION_VOLTAGE (removed for each volt below).
    // Negative because a fuller battery recovers the flywheel faster between balls, so the
    // same RPM shoots farther. ESTIMATE: tune it with a charged battery (see the TeleOp notes).
    public static double RPM_PER_VOLT = -20.0;
    // Voltage readings are clipped to this range before the correction.
    public static double MIN_VOLTAGE = 9.0;
    public static double MAX_VOLTAGE = 14.0;

    // How far past the ends of the table to keep following its slope.
    public static double MAX_EXTRAPOLATION_M = 0.15;

    // Smoothing time constants, so camera noise and voltage sag do not make the flywheel hunt.
    public static double DISTANCE_SMOOTHING_S = 0.15;
    public static double VOLTAGE_SMOOTHING_S = 1.0;
    // A tag that comes back after this long out of view starts the smoothing fresh.
    public static double TAG_REACQUIRE_S = 0.5;
    // The RPM only changes when the new value is at least this far from the current one.
    public static double RPM_HYSTERESIS = 10.0;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private double smoothedDistance = Double.NaN;
    private double smoothedVoltage = Double.NaN;
    private double outputRpm = Double.NaN;
    private boolean tagVisible;

    /**
     * @param distanceMeters camera-to-tag distance this loop, or NaN when no hive tag is in view
     * @param batteryVoltage the latest battery voltage reading
     */
    public void update(double distanceMeters, double batteryVoltage) {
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

        if (Double.isFinite(batteryVoltage) && batteryVoltage > 0.0) {
            double volts = Range.clip(batteryVoltage, MIN_VOLTAGE, MAX_VOLTAGE);
            smoothedVoltage = Double.isNaN(smoothedVoltage)
                    ? volts : smooth(smoothedVoltage, volts, dt, VOLTAGE_SMOOTHING_S);
        }

        if (hasDistance()) {
            double rpm = getTableRpm() + getBatteryCorrectionRpm();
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

    public double getVoltage() {
        return smoothedVoltage;
    }

    /** True when the distance is outside the measured rows, so the RPM is an estimate. */
    public boolean isOutsideMeasured() {
        return hasDistance() && (smoothedDistance < FIRST_MEASURED_M || smoothedDistance > LAST_MEASURED_M);
    }

    public double getTableRpm() {
        return tableRpm(smoothedDistance);
    }

    public double getBatteryCorrectionRpm() {
        return Double.isNaN(smoothedVoltage) ? 0.0 : RPM_PER_VOLT * (smoothedVoltage - CALIBRATION_VOLTAGE);
    }

    static double tableRpm(double distance) {
        int last = DISTANCES_M.length - 1;
        double slope = (TABLE_RPM[last] - TABLE_RPM[0]) / (DISTANCES_M[last] - DISTANCES_M[0]);
        if (distance <= DISTANCES_M[0]) {
            return TABLE_RPM[0] - slope * Math.min(DISTANCES_M[0] - distance, MAX_EXTRAPOLATION_M);
        }
        if (distance >= DISTANCES_M[last]) {
            return TABLE_RPM[last] + slope * Math.min(distance - DISTANCES_M[last], MAX_EXTRAPOLATION_M);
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
