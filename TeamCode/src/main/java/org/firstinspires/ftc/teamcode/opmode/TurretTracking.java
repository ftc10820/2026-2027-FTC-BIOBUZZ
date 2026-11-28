package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import static org.firstinspires.ftc.teamcode.opmode.TrackingConfig.*;

/** Unwrapped mechanical positions. Only the REV motor controller closes the position loop. */
public final class TurretTracking {
    enum Mode { HYBRID, ODOMETRY_ONLY, VISION_ONLY, NO_TARGET, UNWINDING, MANUAL, DISABLED, UNREFERENCED, FAULT }

    static final class Reference {
        final int zero, lastTicks, port, sign;
        final Object controller;
        final double ratio;
        Reference(TurretTracking t) {
            zero = t.zero;
            lastTicks = t.ticks;
            port = t.motor.getPortNumber();
            controller = t.motor.getController();
            ratio = t.ratio;
            sign = t.sign;
        }
    }

    private static final double MAX_TEST_POWER_FRACTION = 0.20;

    private final DcMotorEx motor;
    private final int sign = ENCODER_CCW_SIGN;
    private final double ratio = TURRET_GEAR_RATIO;
    final double ticksPerDegree = MOTOR_TICKS_PER_REV * ratio / 360.0;
    private final double min = SAFE_MIN_DEG, max = SAFE_MAX_DEG;
    private final boolean travelVerified = SAFE_TRAVEL_VERIFIED;
    private final int lowTicks, highTicks;
    private final int testZero;
    private int zero, ticks, sentTicks;
    private int testTargetTicks;
    private boolean testTargetSet;
    private double sentPower;
    boolean referenced, enabled = true, ready;
    Mode mode = Mode.UNREFERENCED;
    String fault = "";
    double actual = Double.NaN, command = Double.NaN, error = Double.NaN;
    private boolean positionMode;
    private long lastLoop, pendingSince, unwindSince, progressAt;
    private int pendingDirection, progressDirection, progressTicks;
    private double destination, holdAngle = Double.NaN;

    public TurretTracking(DcMotorEx motor) {
        this.motor = motor;
        lowTicks = (int)Math.ceil(Math.min(min * sign, max * sign) * ticksPerDegree);
        highTicks = (int)Math.floor(Math.max(min * sign, max * sign) * ticksPerDegree);
        if (motor == null) {
            testZero = 0;
            fail("Turret motor missing");
            return;
        }
        testZero = motor.getCurrentPosition();
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        sample();
    }

    int sample() {
        if (motor != null) ticks = motor.getCurrentPosition();
        actual = referenced ? angleAt(ticks) : Double.NaN;
        return ticks;
    }

    void confirmCentered() {
        if (motor == null) return;
        stop();
        zero = ticks;
        referenced = true;
        actual = 0;
        fault = "";
        positionMode = false;
    }

    Reference checkpoint() { return referenced && fault.isEmpty() ? new Reference(this) : null; }

    boolean restore(Reference r) {
        if (motor == null || r == null || r.controller != motor.getController() || r.port != motor.getPortNumber()
                || r.ratio != ratio || r.sign != sign || Math.abs((long)ticks - r.lastTicks) > 2) return false;
        zero = r.zero;
        referenced = true;
        actual = angleAt(ticks);
        return true;
    }

    boolean safeConfiguration() {
        return travelVerified && SAFE_TRAVEL_VERIFIED && min == SAFE_MIN_DEG && max == SAFE_MAX_DEG
                && sign == ENCODER_CCW_SIGN && ratio == TURRET_GEAR_RATIO && Math.abs(sign) == 1
                && Double.isFinite(ticksPerDegree) && ticksPerDegree > 0 && ticksPerDegree < 10000
                && min >= -180 && min < 0 && max > 0 && max <= 180 && highTicks > lowTicks
                && (long)zero + lowTicks >= Integer.MIN_VALUE && (long)zero + highTicks <= Integer.MAX_VALUE;
    }

    double angleAt(int absolute) { return ((long)absolute - zero) * sign / ticksPerDegree; }

    int ticksAt(double deg) {
        long relative = Math.round(deg * sign * ticksPerDegree);
        return zero + (int)Math.max(lowTicks, Math.min(highTicks, relative));
    }

    /**
     * Commands a bounded encoder-relative test angle using the verified safe-travel config.
     * Test output is capped at 20% power (and the normal tracking power limit).
     */
    public boolean commandTestAngle(double angleDegrees, double powerFraction) {
        if (motor == null || !fault.isEmpty() || !safeTestConfiguration()
                || !Double.isFinite(angleDegrees) || angleDegrees < min || angleDegrees > max
                || !Double.isFinite(powerFraction) || powerFraction <= 0.0
                || powerFraction > Math.min(MAX_TEST_POWER_FRACTION, TRACK_POWER)) {
            stop();
            return false;
        }

        long currentRelativeTicks = ((long)motor.getCurrentPosition() - testZero) * sign;
        if (currentRelativeTicks < lowTicks || currentRelativeTicks > highTicks) {
            stop();
            return false;
        }
        long relativeTarget = Math.round(angleDegrees * sign * ticksPerDegree);
        if (relativeTarget < lowTicks || relativeTarget > highTicks
                || (long)testZero + relativeTarget < Integer.MIN_VALUE
                || (long)testZero + relativeTarget > Integer.MAX_VALUE) {
            stop();
            return false;
        }

        testTargetTicks = testZero + (int)relativeTarget;
        try {
            motor.setTargetPosition(testTargetTicks);
            motor.setTargetPositionTolerance(1);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            positionMode = true;
            motor.setPower(powerFraction);
            sentPower = powerFraction;
            testTargetSet = true;
            return true;
        } catch (RuntimeException ex) {
            fail("Turret test command failed");
            return false;
        }
    }

    /** Returns true when the motor is settled within the requested tolerance of the test target. */
    public boolean isAtTestTarget(double toleranceDegrees) {
        if (motor == null || !testTargetSet || !Double.isFinite(toleranceDegrees)
                || toleranceDegrees < 0.0 || toleranceDegrees > 10.0) {
            return false;
        }
        double toleranceTicks = Math.max(1.0, toleranceDegrees * ticksPerDegree);
        return Math.abs((long)testTargetTicks - motor.getCurrentPosition()) <= toleranceTicks
                && Math.abs(motor.getVelocity()) <= 5.0;
    }

    /** Returns the current encoder angle relative to this instance's INIT reading. */
    public double getTestAngleDegrees() {
        if (motor == null || !Double.isFinite(ticksPerDegree) || ticksPerDegree <= 0.0) {
            return Double.NaN;
        }
        return ((long)motor.getCurrentPosition() - testZero) * sign / ticksPerDegree;
    }

    private boolean safeTestConfiguration() {
        return travelVerified && SAFE_TRAVEL_VERIFIED && min == SAFE_MIN_DEG && max == SAFE_MAX_DEG
                && sign == ENCODER_CCW_SIGN && ratio == TURRET_GEAR_RATIO && Math.abs(sign) == 1
                && Double.isFinite(ticksPerDegree) && ticksPerDegree > 0 && ticksPerDegree < 10000
                && min >= -180 && min < 0 && max > 0 && max <= 180 && highTicks > lowTicks
                && TRACK_POWER > 0 && TRACK_POWER <= 1
                && (long)testZero + lowTicks >= Integer.MIN_VALUE
                && (long)testZero + highTicks <= Integer.MAX_VALUE;
    }

    void update(long now, double primary, double requested, boolean odometry, boolean hybrid, double manual) {
        double dt = lastLoop == 0 ? 0 : Math.min(0.050, (now - lastLoop) * 1e-9);
        lastLoop = now;
        ready = false;
        error = Double.NaN;
        if (!fault.isEmpty() || !referenced || !enabled || !safeConfiguration()) {
            stop();
            mode = !fault.isEmpty() ? Mode.FAULT : !referenced ? Mode.UNREFERENCED : Mode.DISABLED;
            return;
        }
        if ((long)ticks - zero < lowTicks || (long)ticks - zero > highTicks) {
            fail("Encoder outside safe travel");
            return;
        }
        if (!(TRACK_POWER > 0 && TRACK_POWER <= 1 && UNWIND_POWER > 0 && UNWIND_POWER <= 1
                && AIM_TOLERANCE_DEG > 0 && AIM_TOLERANCE_DEG <= 10 && STALL_MS > 0 && UNWIND_TIMEOUT_MS > 0)) {
            fail("Invalid motor settings");
            return;
        }
        if (Math.abs(manual) > 0.1) {
            if (mode != Mode.MANUAL) holdAngle = actual;
            unwindSince = 0;
            pendingDirection = 0;
            mode = Mode.MANUAL;
            holdAngle = Math.max(min, Math.min(max, holdAngle + manual * Math.min(90, Math.max(0, MANUAL_DEG_PER_SEC)) * dt));
            driveTo(holdAngle, TRACK_POWER, now);
            return;
        }
        if (unwindSince != 0) {
            error = destination - actual;
            if (Math.abs(destination - actual) > AIM_TOLERANCE_DEG) {
                if ((now - unwindSince) * 1e-6 >= UNWIND_TIMEOUT_MS) fail("Unwind timed out");
                else driveTo(destination, UNWIND_POWER, now);
                return;
            }
            unwindSince = 0; // Reevaluate this loop's latest primary target.
            pendingDirection = 0;
        }
        if (!Double.isFinite(requested) || !Double.isFinite(primary)) {
            if (mode != Mode.NO_TARGET || !Double.isFinite(holdAngle)) holdAngle = actual;
            mode = Mode.NO_TARGET;
            pendingDirection = 0;
            driveTo(holdAngle, TRACK_POWER, now);
            return;
        }

        mode = odometry ? (hybrid ? Mode.HYBRID : Mode.ODOMETRY_ONLY) : Mode.VISION_ONLY;
        double base = wrap(primary);
        if (base < min && base + 360 <= max) base += 360;
        else if (base > max && base - 360 >= min) base -= 360;
        boolean reachable = base >= min && base <= max;
        double solution;
        if (!reachable) {
            // Stay on the approached flank throughout the rear gap, including across atan2's seam.
            if (!Double.isFinite(holdAngle) || (holdAngle != min && holdAngle != max)) {
                holdAngle = Math.abs(actual) < 1 ? (base < 0 ? min : max) : (actual < 0 ? min : max);
            }
            solution = holdAngle;
            pendingDirection = 0;
        } else {
            // Keep the correction on the branch selected by odometry.
            solution = base + wrap(requested - primary);
            reachable = solution >= min && solution <= max;
            holdAngle = Double.NaN;
            if (Math.abs(base - actual) > 180) {
                int direction = base < actual ? -1 : 1;
                if (pendingDirection != direction) { pendingDirection = direction; pendingSince = now; }
                // Require a sustained request just across the boundary. Deeper crossings latch immediately.
                boolean atEdge = Math.min(base - min, max - base) <= Math.max(0, WRAP_HYSTERESIS_DEG);
                if (atEdge && (now - pendingSince) * 1e-6 < Math.max(0, WRAP_SETTLE_MS)) {
                    driveTo(actual, TRACK_POWER, now);
                    return;
                }
                destination = base;
                unwindSince = now;
                mode = Mode.UNWINDING;
                error = destination - actual;
                driveTo(destination, UNWIND_POWER, now);
                return;
            }
            pendingDirection = 0;
        }
        error = (reachable ? solution : wrap(requested)) - actual;
        ready = reachable && Math.abs(error) <= AIM_TOLERANCE_DEG;
        driveTo(Math.max(min, Math.min(max, solution)), TRACK_POWER, now);
    }

    private void driveTo(double degrees, double power, long now) {
        if (!Double.isFinite(degrees)) { fail("Invalid turret target"); return; }
        int target = ticksAt(degrees);
        command = angleAt(target);
        if (!positionMode || sentTicks != target) {
            motor.setTargetPosition(target);
            sentTicks = target;
        }
        if (!positionMode) {
            motor.setTargetPositionTolerance(1);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            positionMode = true;
        }
        if (sentPower != power) { motor.setPower(power); sentPower = power; }

        int direction = Math.abs(command - actual) <= AIM_TOLERANCE_DEG ? 0 : Integer.compare(target, ticks);
        if (direction == 0 || direction != progressDirection || direction * ((long)ticks - progressTicks) >= 2) {
            progressAt = now;
            progressTicks = ticks;
            progressDirection = direction;
        } else if ((now - progressAt) * 1e-6 >= STALL_MS) {
            fail("Turret encoder stalled");
        }
    }

    void fail(String message) {
        fault = message;
        mode = Mode.FAULT;
        // A failed motor write may have reached the controller even if the SDK threw.
        sentPower = Double.NaN;
        stop();
    }

    public void stop() {
        if (motor != null && sentPower != 0) {
            try {
                motor.setPower(0);
                sentPower = 0;
            } catch (RuntimeException ex) {
                sentPower = Double.NaN; // Retry on the next loop.
                mode = Mode.FAULT;
                fault = "Turret shutdown unconfirmed";
            }
        }
        ready = false;
        unwindSince = 0;
        pendingDirection = progressDirection = 0;
        holdAngle = command = Double.NaN;
    }
}
