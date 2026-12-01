package org.firstinspires.ftc.teamcode.opmode;

/**
 * Shared field and mechanism settings used by vision and turret tracking.
 *
 * This checkout does not contain verified field/tag geometry or turret encoder/travel
 * calibration. The turret-related values therefore deliberately fail closed: no safe travel
 * is certified and the scale/power values are zero. Do not enable turret tracking until these
 * settings have been measured and reviewed on the robot.
 */
public final class TrackingConfig {
    public enum Alliance { RED, BLUE }
    public enum StartingSide { GARDEN, LOADING }
    public enum HiveSide { LEFT, RIGHT }

    /** No verified camera-to-field alignment height is available. */
    public static final double CAMERA_HEIGHT_IN = 0.0;

    /** Extra Limelight transport latency beyond reported capture/targeting latency. */
    public static final double TRANSPORT_DELAY_MS = 0.0;

    // Software travel bounds relative to the turret encoder zero captured at INIT.
    // Physical turret calibration is still unverified, so SAFE_TRAVEL_VERIFIED remains false.
    public static final double MOTOR_TICKS_PER_REV = 0.0;
    public static final double TURRET_GEAR_RATIO = 0.0;
    /** Sign placeholder only; turret motion remains disabled while safe travel is unverified. */
    public static final int ENCODER_CCW_SIGN = 1;
    public static final double SAFE_MIN_DEG = -135.0;
    public static final double SAFE_MAX_DEG = 135.0;
    public static final boolean SAFE_TRAVEL_VERIFIED = false;

    public static final double TRACK_POWER = 0.0;
    public static final double UNWIND_POWER = 0.0;
    public static final double AIM_TOLERANCE_DEG = 0.0;
    public static final double STALL_MS = 0.0;
    public static final double UNWIND_TIMEOUT_MS = 0.0;
    public static final double MANUAL_DEG_PER_SEC = 0.0;
    public static final double WRAP_HYSTERESIS_DEG = 0.0;
    public static final double WRAP_SETTLE_MS = 0.0;

    private TrackingConfig() { }

    /** Wraps an angle to [-180, 180). This is math-only and does not imply turret calibration. */
    public static double wrap(double degrees) {
        if (!Double.isFinite(degrees)) return Double.NaN;
        double wrapped = degrees % 360.0;
        if (wrapped >= 180.0) wrapped -= 360.0;
        if (wrapped < -180.0) wrapped += 360.0;
        return wrapped;
    }

    /**
     * Returns null because this project's tag-ID-to-hive-side map is not present or verified.
     * Vision consumers treat null as ineligible rather than guessing from an ID.
     */
    public static HiveSide sideOf(Alliance alliance, int fiducialId) {
        return null;
    }
}
