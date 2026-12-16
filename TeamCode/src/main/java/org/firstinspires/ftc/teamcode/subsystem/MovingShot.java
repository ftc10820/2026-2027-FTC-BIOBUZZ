package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;

/**
 * Aiming while the robot moves.
 *
 * A ball keeps the robot's velocity when it leaves the shooter, like a ball thrown from a moving car. So while
 * the robot moves, the turret aims at a "virtual target": the real target moved back against the robot's motion
 * by the robot's velocity times the ball's flight time. A ball shot at the virtual target drifts onto the real
 * one. Strafing past the hive, the turret turns a little toward the side the robot came from. The shift is
 * proportional to the robot's speed, so it is zero once the robot stops, and the turret goes back to the
 * stationary aim by itself.
 *
 * Driving toward the hive the virtual target is nearer, and driving away it is farther. The shooter RPM follows
 * that distance (RPM_ADJUST_SCALE).
 *
 * The turret's position control runs behind an aim that keeps moving, so the turret is sent where it should
 * point LOOKAHEAD_S from now.
 *
 * Call updateVelocity() every loop with the odometry velocity, then solve(). This class only does the math:
 * field coordinates in inches, angles in radians counterclockwise, velocities in inches and radians per second.
 * The public static values can be changed live from FTC Dashboard under "MovingShot".
 */
@Config
public class MovingShot {
    // The ball's flight time (s) at two distances (in), measured from the turret's turning point to the aim
    // point: the "in away" number on the TeleOp "Aiming at" telemetry line. Between the two it is filled in, and
    // past them it holds. NOT MEASURED: 0.75 s is a guess for every distance. On the robot 0.5 s gave too little
    // lead (2026-12-13). Tune it by shooting while strafing: add (how far the balls landed toward the side the
    // robot drives, in inches) / (the robot's speed, in/s) to both. Turret lag left over after LOOKAHEAD_S also
    // shrinks the lead while strafing, and this makes up for it too. Or film stationary shots in slow motion and
    // divide the frames from the ball leaving the shooter to it reaching the CELL by the frame rate.
    public static double NEAR_DISTANCE_IN = 50.0;
    public static double NEAR_FLIGHT_TIME_S = 0.75;
    public static double FAR_DISTANCE_IN = 100.0;
    public static double FAR_FLIGHT_TIME_S = 0.75;

    // The turret is sent where it should point this long from now, because its position control runs behind an
    // aim that keeps moving. A starting guess: tune it with the TeleOp "Turret lag" telemetry. 0 turns it off.
    public static double LOOKAHEAD_S = 0.1;

    // How much of the virtual target's change in distance the shooter RPM follows. 1 = all of it. 0 = none: the
    // RPM then follows the real distance only, as when standing still.
    public static double RPM_ADJUST_SCALE = 1.0;

    // Smooths the odometry velocity, so its noise does not shake the turret.
    public static double VELOCITY_SMOOTHING_S = 0.05;
    // Up to these speeds the robot counts as stopped, so sensor noise does not move the aim while it is parked.
    // The full lead starts at twice these speeds, so it does not jump on when the robot starts moving.
    public static double SPEED_DEADBAND_IN_PER_S = 2.0;
    public static double TURN_DEADBAND_DEG_PER_S = 5.0;

    // A velocity older than this is not used: the robot counts as stopped.
    private static final long MAX_VELOCITY_AGE_NS = 250_000_000L;
    // The flight time depends on the distance to the virtual target, which depends on the flight time. A few
    // rounds make them agree.
    private static final int SOLVE_ROUNDS = 3;
    private static final double MIN_DISTANCE_IN = 1.0;
    private static final double METERS_PER_INCH = 0.0254;

    private boolean hasVelocity;
    private long velocityNanos;
    // The smoothed velocity of the robot point the odometry follows, in field directions, and its turn rate.
    private double fieldVx;
    private double fieldVy;
    private double turnRate;

    /**
     * Call every loop with the odometry velocity in the robot's directions (forward, left, counterclockwise),
     * as drive.updatePoseEstimate() returns it, and the robot's field heading.
     */
    public void updateVelocity(long nowNanos, double heading, double forwardInPerS, double leftInPerS,
                               double ccwRadPerS) {
        if (!Double.isFinite(heading) || !Double.isFinite(forwardInPerS) || !Double.isFinite(leftInPerS)
                || !Double.isFinite(ccwRadPerS)) {
            reset();
            return;
        }
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double vx = forwardInPerS * cos - leftInPerS * sin;
        double vy = forwardInPerS * sin + leftInPerS * cos;
        long sinceNanos = nowNanos - velocityNanos;
        if (!hasVelocity || sinceNanos <= 0 || sinceNanos > MAX_VELOCITY_AGE_NS
                || !(VELOCITY_SMOOTHING_S > 0.0)) {
            // The first reading, or the first after a long gap: start from it.
            fieldVx = vx;
            fieldVy = vy;
            turnRate = ccwRadPerS;
        } else {
            double dt = sinceNanos / 1e9;
            double blend = dt / (VELOCITY_SMOOTHING_S + dt);
            fieldVx += blend * (vx - fieldVx);
            fieldVy += blend * (vy - fieldVy);
            turnRate += blend * (ccwRadPerS - turnRate);
        }
        hasVelocity = true;
        velocityNanos = nowNanos;
    }

    /** Forgets the velocity, so the robot counts as stopped until the next updateVelocity(). */
    public void reset() {
        hasVelocity = false;
    }

    /**
     * The moving aim at a target, from the turret's turning point (turretX, turretY) on a robot with this field
     * heading. turretForwardIn and turretLeftIn are where the turning point is on the robot, from the point the
     * odometry follows. lookaheadS = 0 gives where the turret should point now; LOOKAHEAD_S gives where to send
     * it. While the robot counts as stopped, the aim shift and the lead are 0.
     */
    public Solution solve(long nowNanos, double lookaheadS, double turretX, double turretY, double heading,
                          double turretForwardIn, double turretLeftIn, double targetX, double targetY) {
        double dx = targetX - turretX;
        double dy = targetY - turretY;
        double distance = Math.hypot(dx, dy);
        Solution stopped = new Solution(0.0, 0.0, flightTimeSeconds(distance), distance, distance, 0.0, 0.0);
        if (!hasVelocity || nowNanos - velocityNanos > MAX_VELOCITY_AGE_NS || !(distance >= MIN_DISTANCE_IN)
                || !Double.isFinite(heading)) {
            return stopped;
        }

        // The velocity, without the sensor noise near zero.
        double linearScale = deadbandScale(Math.hypot(fieldVx, fieldVy), SPEED_DEADBAND_IN_PER_S);
        double vx = fieldVx * linearScale;
        double vy = fieldVy * linearScale;
        double turn = turnRate * deadbandScale(Math.abs(turnRate), Math.toRadians(TURN_DEADBAND_DEG_PER_S));
        // The turret's turning point moves with the robot point the odometry follows, plus the turn about it.
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double offsetX = turretForwardIn * cos - turretLeftIn * sin;
        double offsetY = turretForwardIn * sin + turretLeftIn * cos;
        double turretVx = vx - turn * offsetY;
        double turretVy = vy + turn * offsetX;

        // Where the turret's turning point and the robot's heading will be lookaheadS from now.
        double ahead = Double.isFinite(lookaheadS) ? Math.max(0.0, lookaheadS) : 0.0;
        double launchX = turretX + turretVx * ahead;
        double launchY = turretY + turretVy * ahead;
        double launchHeading = heading + turn * ahead;

        // The virtual target: the real one moved back by the turret's velocity times the flight time.
        double flight = flightTimeSeconds(Math.hypot(targetX - launchX, targetY - launchY));
        for (int round = 0; round < SOLVE_ROUNDS; round++) {
            flight = flightTimeSeconds(Math.hypot(targetX - turretVx * flight - launchX,
                    targetY - turretVy * flight - launchY));
        }
        double virtualX = targetX - turretVx * flight;
        double virtualY = targetY - turretVy * flight;
        double virtualDistance = Math.hypot(virtualX - launchX, virtualY - launchY);

        double virtualDirection = Math.atan2(virtualY - launchY, virtualX - launchX);
        double aimShift = normalizeRadians(virtualDirection - launchHeading - (Math.atan2(dy, dx) - heading));
        double lead = normalizeRadians(virtualDirection - Math.atan2(targetY - launchY, targetX - launchX));
        double shotDistance = distance + RPM_ADJUST_SCALE * (virtualDistance - distance);
        // How fast the stationary aim (the target's direction from the turret, measured from the robot's
        // forward direction) turns as the turret's turning point moves and the robot turns.
        double aimRate = (dy * turretVx - dx * turretVy) / (distance * distance) - turn;

        Solution moving = new Solution(aimShift, lead, flight, distance, shotDistance,
                Math.hypot(turretVx, turretVy), aimRate);
        return moving.isFinite() ? moving : stopped;
    }

    /** The flight time (s) for this distance (in), from the NEAR and FAR values. */
    public static double flightTimeSeconds(double distanceIn) {
        double time = NEAR_FLIGHT_TIME_S;
        if (FAR_DISTANCE_IN > NEAR_DISTANCE_IN && Double.isFinite(distanceIn)) {
            double fraction = (distanceIn - NEAR_DISTANCE_IN) / (FAR_DISTANCE_IN - NEAR_DISTANCE_IN);
            fraction = Math.max(0.0, Math.min(1.0, fraction));
            time = NEAR_FLIGHT_TIME_S + fraction * (FAR_FLIGHT_TIME_S - NEAR_FLIGHT_TIME_S);
        }
        return Double.isFinite(time) ? Math.max(0.0, time) : 0.0;
    }

    /**
     * The Limelight camera-to-tag distance (m) a stationary shot over shotDistanceIn would show, given that the
     * camera showed cameraMeters while the turret's turning point was distanceIn from the tags it measured to
     * (both distances flat, along the floor). The camera is cameraForwardIn in front of the turning point, toward
     * the tags. Its height below the tags does not change, so only the flat part of the distance changes. NaN if
     * the numbers do not fit together.
     */
    public static double cameraDistanceForShot(double cameraMeters, double distanceIn, double shotDistanceIn,
                                               double cameraForwardIn) {
        if (shotDistanceIn == distanceIn) {
            return cameraMeters;
        }
        double flat = Math.max(0.0, distanceIn - cameraForwardIn) * METERS_PER_INCH;
        double shotFlat = Math.max(0.0, shotDistanceIn - cameraForwardIn) * METERS_PER_INCH;
        double squared = cameraMeters * cameraMeters - flat * flat + shotFlat * shotFlat;
        return squared > 0.0 && Double.isFinite(squared) ? Math.sqrt(squared) : Double.NaN;
    }

    /** 0 up to the deadband, rising to 1 at twice the deadband. */
    private static double deadbandScale(double magnitude, double deadband) {
        if (!(deadband > 0.0)) {
            return 1.0;
        }
        return Math.max(0.0, Math.min(1.0, (magnitude - deadband) / deadband));
    }

    private static double normalizeRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /** One loop's moving aim. Angles are radians, counterclockwise. */
    public static final class Solution {
        /** Add to the stationary aim to get the moving aim: the lead, plus the lookahead. */
        public final double aimShiftRad;
        /** The lead alone: the angle from the real target to the virtual one, seen from where the ball leaves. */
        public final double leadRad;
        public final double flightTimeS;
        /** From the turret's turning point to the real target now (in). */
        public final double distanceIn;
        /** The distance to pick the shooter RPM for (in). The same as distanceIn while the robot is stopped. */
        public final double shotDistanceIn;
        /** The turret turning point's speed that the lead uses (in/s). 0 while the robot counts as stopped. */
        public final double speedInPerS;
        /** How fast the stationary aim turns relative to the robot (radians per second). */
        public final double aimRateRadPerS;

        Solution(double aimShiftRad, double leadRad, double flightTimeS, double distanceIn, double shotDistanceIn,
                 double speedInPerS, double aimRateRadPerS) {
            this.aimShiftRad = aimShiftRad;
            this.leadRad = leadRad;
            this.flightTimeS = flightTimeS;
            this.distanceIn = distanceIn;
            this.shotDistanceIn = shotDistanceIn;
            this.speedInPerS = speedInPerS;
            this.aimRateRadPerS = aimRateRadPerS;
        }

        boolean isFinite() {
            return Double.isFinite(aimShiftRad) && Double.isFinite(leadRad) && Double.isFinite(flightTimeS)
                    && Double.isFinite(distanceIn) && Double.isFinite(shotDistanceIn)
                    && Double.isFinite(speedInPerS) && Double.isFinite(aimRateRadPerS);
        }
    }
}
