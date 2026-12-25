package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Picks the flywheel RPM from the smoothed Limelight camera-to-hive-tag distance.
 *
 * The table is filled in between its rows. Past either end it keeps changing at that end's slope
 * (BELOW_TABLE_RPM_PER_M, ABOVE_TABLE_RPM_PER_M) for at most MAX_EXTRAPOLATION_M, then holds. When
 * the tag drops out of view, getRpm() (autos) keeps using the last distance it saw, and
 * getRpmWhileTagSeen() (TeleOp) switches to a fixed no-tag RPM once the tag has been gone TAG_LOST_S.
 *
 * Bad camera frames are checked against odometry. The camera distance and the odometry distance to the hive
 * tags change together as the robot drives, so the difference between them hardly changes. A reading that
 * suddenly changes that difference by more than MAX_DISTANCE_JUMP_M is a bad frame (a tag half in view, motion
 * blur) and is ignored, unless the readings keep agreeing on the new value for NEW_DISTANCE_CONFIRM_S, which
 * means the change is real (the odometry drifted or was reset). The very first reading has nothing to compare
 * with, so it waits for that confirmation too.
 *
 * Call update() once per loop, then getRpm() or getRpmWhileTagSeen(). The public static values can be
 * changed live from FTC Dashboard under "DistanceShooterSpeed".
 */
@Config
public class DistanceShooterSpeed {
    // Camera-to-tag distance (m) and the flywheel RPM to shoot at from there. Measured at about
    // 10-11 V, then raised 100 RPM each because shots were landing short, then lowered 50 RPM each because
    // they overshot (was 1650, 1700, 1750, 1750, 1750, 1800), then raised 25 RPM each, every row
    // (was 1600, 1650, 1700, 1700, 1700, 1750, 1765, 1795, ... 2035). Keep the distances in increasing order.
    // Only 1.30 to 1.55 m were measured. The rows from 1.60 m to 2.50 m are NOT measured: they rise
    // 300 RPM per m, and are 25 RPM above a line from 1775 at 1.55 m (raised 25 each on 2026-12-24, were
    // 1790 to 2060). That slope is half the measured rows' overall slope (600 RPM per m, from
    // 1625 at 1.30 m to 1775 at 1.55 m), close to the measured 1.40 to 1.55 m trend. They were at 600 RPM per m
    // (1780, 1840, 1900, 1960, 2020, 2080, 2140, 2200, 2260, 2320) and overshot. Replace them with measured
    // values as you test.
    private static final double[] DISTANCES_M = {1.30, 1.35, 1.40, 1.45, 1.50, 1.55,
            1.60, 1.70, 1.80, 1.90, 2.00, 2.10, 2.20, 2.30, 2.40, 2.50};
    private static final double[] TABLE_RPM = {1625, 1675, 1725, 1725, 1725, 1775,
            1815, 1845, 1875, 1905, 1935, 1965, 1995, 2025, 2055, 2085};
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
    // getRpmWhileTagSeen() switches to the no-tag RPM after the tag has been out of view this long. A shorter
    // dropout (a blurry frame) keeps the distance's RPM, so the flywheel does not jump back and forth.
    public static double TAG_LOST_S = 0.3;
    // The RPM only changes when the new value is at least this far from the current one.
    public static double RPM_HYSTERESIS = 10.0;
    // A camera reading whose camera-minus-odometry distance is more than this from the one in use is not used
    // (see the class comment). The distances that sent the shooter to full power were about 1 m too far.
    public static double MAX_DISTANCE_JUMP_M = 0.25;
    // ...unless the readings agree on the new value for this long. Keep it above InitOpMode's
    // MAX_RESULT_AGE_MS (0.1 s), so one camera frame read over several loops cannot confirm itself.
    public static double NEW_DISTANCE_CONFIRM_S = 0.2;
    // A gap in those readings longer than this starts the confirmation over.
    private static final double CONFIRM_MAX_GAP_S = 0.1;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private double smoothedDistance = Double.NaN;
    private double outputRpm = Double.NaN;
    private boolean tagVisible;
    private boolean readingRejected;
    // Camera distance minus odometry distance, smoothed over the readings used. NaN until the first one.
    private double cameraMinusOdometry = Double.NaN;
    // Readings that jumped away from it: their camera-minus-odometry distance, when they started, and when one
    // was last seen.
    private double jumpCameraMinusOdometry = Double.NaN;
    private final ElapsedTime sinceJumpStarted = new ElapsedTime();
    private final ElapsedTime sinceJumpSeen = new ElapsedTime();

    /**
     * @param distanceMeters camera-to-tag distance this loop, or NaN when no hive tag is in view
     * @param odometryMeters odometry distance to the aimed CELL's tags this loop (see
     *                       InitOpMode.getOdometryHiveDistanceMeters()), or NaN if unknown, which uses the
     *                       camera reading without the check. It does not have to match the camera distance,
     *                       only change with it.
     */
    public void update(double distanceMeters, double odometryMeters) {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        boolean reading = Double.isFinite(distanceMeters) && distanceMeters > 0.0;
        boolean use = reading;
        boolean startFresh = false;
        if (reading && Double.isFinite(odometryMeters)) {
            double difference = distanceMeters - odometryMeters;
            if (Double.isFinite(cameraMinusOdometry)
                    && Math.abs(difference - cameraMinusOdometry) <= MAX_DISTANCE_JUMP_M) {
                // Matches the distance in use, after allowing for how far the robot moved.
                jumpCameraMinusOdometry = Double.NaN;
            } else if (Double.isFinite(jumpCameraMinusOdometry)
                    && sinceJumpSeen.seconds() <= CONFIRM_MAX_GAP_S
                    && Math.abs(difference - jumpCameraMinusOdometry) <= MAX_DISTANCE_JUMP_M) {
                // Agrees with the readings since the jump: use it once they have held together long enough.
                sinceJumpSeen.reset();
                use = sinceJumpStarted.seconds() >= NEW_DISTANCE_CONFIRM_S;
                if (use) {
                    startFresh = true;
                    jumpCameraMinusOdometry = Double.NaN;
                }
            } else {
                // A new jump, or the first reading: wait to see whether the next readings agree.
                jumpCameraMinusOdometry = difference;
                sinceJumpStarted.reset();
                sinceJumpSeen.reset();
                use = false;
            }
        }
        readingRejected = reading && !use;
        tagVisible = use;

        if (use) {
            if (startFresh || Double.isNaN(smoothedDistance) || sinceTagSeen.seconds() > TAG_REACQUIRE_S) {
                smoothedDistance = distanceMeters;
            } else {
                smoothedDistance = smooth(smoothedDistance, distanceMeters, dt, DISTANCE_SMOOTHING_S);
            }
            if (Double.isFinite(odometryMeters)) {
                double difference = distanceMeters - odometryMeters;
                cameraMinusOdometry = startFresh || Double.isNaN(cameraMinusOdometry)
                        ? difference : smooth(cameraMinusOdometry, difference, dt, DISTANCE_SMOOTHING_S);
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

    /**
     * TeleOp: the RPM for the tag distance while a hive tag is in view, or noTagRpm once no hive tag has been
     * in view for TAG_LOST_S (and before the first one is seen).
     */
    public double getRpmWhileTagSeen(double noTagRpm) {
        return isTagLost() ? noTagRpm : getRpm(noTagRpm);
    }

    /** True when no hive tag distance has been used for TAG_LOST_S, or none has been used yet. */
    public boolean isTagLost() {
        return !hasDistance() || (!tagVisible && sinceTagSeen.seconds() > TAG_LOST_S);
    }

    /** True once a hive tag distance has been used. */
    public boolean hasDistance() {
        return !Double.isNaN(smoothedDistance);
    }

    /** True when the last update() used a hive tag distance. */
    public boolean isTagVisible() {
        return tagVisible;
    }

    /** True when the last update() had a hive tag distance but did not use it (see the class comment). */
    public boolean isReadingRejected() {
        return readingRejected;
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
