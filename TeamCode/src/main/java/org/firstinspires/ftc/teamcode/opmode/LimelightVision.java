package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

import static org.firstinspires.ftc.teamcode.opmode.TrackingConfig.*;

public final class LimelightVision {
    private static final long MAX_FRAME_AGE_MS = 100;

    /** Immutable snapshot for consumers that need to make decisions from one accepted frame. */
    public static final class TargetReading {
        public final boolean valid;
        public final int fiducialId;
        public final double txDegrees;
        public final double tyDegrees;
        public final double cameraRangeMeters;
        /** Monotonic capture time in seconds, suitable for frame de-duplication within this process. */
        public final double frameTimestamp;

        private TargetReading(boolean valid, int fiducialId, double txDegrees,
                              double tyDegrees, double cameraRangeMeters, double frameTimestamp) {
            this.valid = valid;
            this.fiducialId = fiducialId;
            this.txDegrees = txDegrees;
            this.tyDegrees = tyDegrees;
            this.cameraRangeMeters = cameraRangeMeters;
            this.frameTimestamp = frameTimestamp;
        }
    }

    /** Immutable result from an explicitly requested field-pose read. */
    public static final class FieldPoseSnapshot {
        public final boolean valid;
        public final double xInches;
        public final double yInches;
        public final double headingDegrees;
        public final double headingRadians;
        /** Raw SDK frame timestamp, retained for detecting reuse of the same camera frame. */
        public final double frameTimestamp;
        public final long frameAgeMs;
        public final int tagCount;
        public final String failureReason;

        private FieldPoseSnapshot(boolean valid, double xInches, double yInches,
                                  double headingDegrees, double headingRadians,
                                  double frameTimestamp, long frameAgeMs, int tagCount,
                                  String failureReason) {
            this.valid = valid;
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingDegrees = headingDegrees;
            this.headingRadians = headingRadians;
            this.frameTimestamp = frameTimestamp;
            this.frameAgeMs = frameAgeMs;
            this.tagCount = tagCount;
            this.failureReason = failureReason;
        }
    }

    private final Limelight3A camera;
    private final int selectedPipeline;
    private final boolean switchAccepted;
    private ScheduledExecutorService statusPoller;
    private volatile int runningPipeline = -1;
    private final FrameClock clock = new FrameClock();
    boolean newFrame;
    boolean ambiguous;
    long capture;
    HiveTargeting.Observation observation;
    private String tagIds = "";
    private FiducialResult target, detected;

    public LimelightVision(Limelight3A camera, int selectedPipeline) {
        this.camera = camera;
        this.selectedPipeline = selectedPipeline;
        if (camera == null) {
            switchAccepted = false;
        } else {
            boolean accepted = false;
            try {
                camera.setPollRateHz(100);
                accepted = camera.pipelineSwitch(selectedPipeline);
                camera.start();
            } catch (RuntimeException ignored) {
                // A disconnected camera must not prevent driver control.
            }
            switchAccepted = accepted;
        }
    }

    public void startStatusPolling() {
        if (camera == null) {
            return;
        }
        // getStatus() performs HTTP I/O. Keep it off the driver control loop.
        statusPoller = Executors.newSingleThreadScheduledExecutor();
        statusPoller.scheduleWithFixedDelay(new Runnable() {
            @Override
            public void run() {
                LLStatus status = camera.getStatus();
                runningPipeline = status == null
                        || (status.getName().isEmpty() && status.getPipelineType().isEmpty())
                        ? -1 : status.getPipelineIndex();
            }
        }, 0, 250, TimeUnit.MILLISECONDS);
    }

    /** SDK 12 ts is camera uptime in ms. The SDK stamps wall time before parsing, after HTTP. */
    static final class FrameClock {
        private double last = Double.NaN, minOffset;
        private long lastArrival;
        long capture(double ts, long ageMs, double cl, double tl, long now) {
            if (!(ts > 0 && Double.isFinite(ts)) || ageMs < 0 || ageMs > MAX_FRAME_AGE_MS
                    || ts == last) return 0;
            long receipt = now - ageMs * 1_000_000L;
            double offset = receipt - ts * 1e6;
            if (!Double.isFinite(last) || ts < last || receipt - lastArrival > 1_000_000_000L) {
                last = ts;
                lastArrival = receipt;
                minOffset = offset;
                return 0; // Need advancing camera time before using a new clock epoch.
            }
            last = ts;
            lastArrival = receipt;
            minOffset = Math.min(offset, minOffset);
            if (!(cl >= 0 && tl > 0 && TRANSPORT_DELAY_MS >= 0)) return 0;
            long t = (long)(ts * 1e6 + minOffset - (cl + tl + TRANSPORT_DELAY_MS) * 1e6);
            return t > 0 && t <= now && (now - t) * 1e-6 <= MAX_FRAME_AGE_MS ? t : 0;
        }
    }

    public void update() { update(null, System.nanoTime()); }

    void update(HiveSide wanted, long now) {
        newFrame = ambiguous = false;
        LLResult result = camera == null ? null : camera.getLatestResult();
        if (result != null && result.getTimestamp() > 0 && statusPoller == null)
            runningPipeline = result.getPipelineIndex();
        if (result == null || result.getPipelineIndex() != selectedPipeline) {
            clearTarget();
            return;
        }
        double ts = result.getTimestamp();
        long age = result.getStaleness();
        if (age < 0 || age > MAX_FRAME_AGE_MS || !Double.isFinite(ts)) {
            clearTarget();
            return;
        }
        if (ts == clock.last) {
            if (!result.isValid() || capture == 0 || (now - capture) * 1e-6 > MAX_FRAME_AGE_MS
                    || (wanted != null && target != null && sideOf(alliance(), target.getFiducialId()) != wanted)) {
                clearTarget();
            }
            return;
        }
        clearTarget();
        capture = clock.capture(ts, age, result.getCaptureLatency(), result.getTargetingLatency(), now);
        newFrame = true;
        if (!result.isValid()) return;
        List<FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;
        StringBuilder ids = new StringBuilder();
        boolean eligible = false;
        for (FiducialResult tag : tags) {
            if (tag == null) continue;
            int id = tag.getFiducialId();
            HiveSide side = sideOf(alliance(), id);
            if (selectedPipeline != InitOpMode.PIPE_ANY_HIVE && (side == null || (wanted != null && wanted != side))) continue;
            if (ids.length() != 0) ids.append(", ");
            ids.append(id);
            if (!Double.isFinite(tag.getTargetXDegrees()) || Math.abs(tag.getTargetXDegrees()) > 90
                    || !Double.isFinite(tag.getTargetYDegrees()) || !(tag.getTargetArea() > 0)) continue;
            eligible = true;
            if (detected == null || detected.getTargetArea() < tag.getTargetArea()) detected = tag;
            if (selectedPipeline == InitOpMode.PIPE_ANY_HIVE) {
                if (target == null || tag.getTargetArea() > target.getTargetArea()) target = tag;
                continue;
            }
            if (capture == 0 || (target != null && target.getTargetArea() >= tag.getTargetArea())) continue;
            Pose3D tagInCam = tag.getTargetPoseCameraSpace(), camInTag = tag.getCameraPoseTargetSpace();
            if (tagInCam == null || camInTag == null) continue;
            Position p = tagInCam.getPosition().toUnit(DistanceUnit.INCH);
            Position q = camInTag.getPosition().toUnit(DistanceUnit.INCH);
            HiveTargeting.Observation obs = HiveTargeting.observe(alliance(), id, p.x, p.y, p.z, q.x, q.y, q.z);
            if (obs != null) {
                target = tag;
                observation = obs;
            }
        }
        if (observation == null && eligible && capture > 0 && selectedPipeline != InitOpMode.PIPE_ANY_HIVE) {
            selectPair(tags, wanted);
        }
        tagIds = ids.toString();
        ambiguous = capture > 0 && eligible && observation == null;
    }

    private void selectPair(List<FiducialResult> tags, HiveSide wanted) {
        int bestSpan = 0;
        for (FiducialResult low : tags) {
            if (low == null || !(low.getTargetArea() > 0)) continue;
            int id = low.getFiducialId();
            HiveSide side = sideOf(alliance(), id);
            if (side == null || (wanted != null && wanted != side)) continue;
            for (FiducialResult high : tags) {
                if (high == null || !(high.getTargetArea() > 0)) continue;
                int other = high.getFiducialId(), span = other - id;
                if (span <= bestSpan || sideOf(alliance(), other) != side) continue;
                HiveTargeting.Observation o = HiveTargeting.observePair(alliance(), id,
                        low.getTargetXDegreesNoCrosshair(), low.getTargetYDegreesNoCrosshair(), other,
                        high.getTargetXDegreesNoCrosshair(), high.getTargetYDegreesNoCrosshair());
                if (o != null) { target = low; observation = o; bestSpan = span; }
            }
        }
    }

    private Alliance alliance() {
        return selectedPipeline == InitOpMode.PIPE_RED_HIVE ? Alliance.RED : Alliance.BLUE;
    }

    private void clearTarget() {
        target = detected = null;
        observation = null;
        tagIds = "";
    }

    /**
     * Returns a snapshot only when the accepted frame has a usable capture timestamp and is fresh.
     * Range is the camera-to-tag distance in meters; the timestamp is monotonic seconds.
     */
    public TargetReading getTargetReading() {
        FiducialResult currentTarget = target;
        long now = System.nanoTime();
        if (currentTarget == null || capture <= 0 || now < capture
                || now - capture > TimeUnit.MILLISECONDS.toNanos(MAX_FRAME_AGE_MS)) {
            return new TargetReading(false, -1, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN);
        }

        double rangeMeters = distanceMeters(currentTarget);
        if (!Double.isFinite(rangeMeters) || rangeMeters <= 0.0) {
            return new TargetReading(false, -1, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN);
        }
        return new TargetReading(true, currentTarget.getFiducialId(),
                currentTarget.getTargetXDegrees(), currentTarget.getTargetYDegrees(),
                rangeMeters, capture * 1e-9);
    }

    /**
     * Reads exactly one latest-result snapshot when called. Calibration code calls this only on
     * the operator's capture edge; this method never updates the drive/localizer. Freshness is
     * determined from SDK staleness, the configured pipeline, result validity, tag count, and
     * finite pose coordinates. Limelight field coordinates are converted from meters to inches.
     */
    public FieldPoseSnapshot getFieldPoseSnapshot() {
        if (camera == null) {
            return invalidFieldPose("Limelight unavailable", Double.NaN, -1, 0);
        }
        try {
            LLResult result = camera.getLatestResult();
            if (result == null) {
                return invalidFieldPose("No Limelight result", Double.NaN, -1, 0);
            }
            double timestamp = result.getTimestamp();
            long ageMs = result.getStaleness();
            int tagCount = result.getBotposeTagCount();
            if (result.getPipelineIndex() != selectedPipeline) {
                return invalidFieldPose("Wrong pipeline", timestamp, ageMs, tagCount);
            }
            if (!Double.isFinite(timestamp) || timestamp <= 0.0
                    || ageMs < 0 || ageMs > MAX_FRAME_AGE_MS) {
                return invalidFieldPose("Pose frame stale or timestamp unavailable", timestamp,
                        ageMs, tagCount);
            }
            if (!result.isValid()) {
                return invalidFieldPose("Limelight result invalid", timestamp, ageMs, tagCount);
            }
            if (tagCount < 1) {
                return invalidFieldPose("No AprilTag botpose contributors", timestamp, ageMs, tagCount);
            }
            Pose3D botpose = result.getBotpose();
            if (botpose == null || botpose.getPosition() == null
                    || botpose.getOrientation() == null) {
                return invalidFieldPose("Botpose unavailable", timestamp, ageMs, tagCount);
            }
            Position position = botpose.getPosition().toUnit(DistanceUnit.INCH);
            double headingDegrees = botpose.getOrientation().getYaw(AngleUnit.DEGREES);
            double headingRadians = botpose.getOrientation().getYaw(AngleUnit.RADIANS);
            if (position == null || !Double.isFinite(position.x) || !Double.isFinite(position.y)
                    || !Double.isFinite(headingDegrees) || !Double.isFinite(headingRadians)) {
                return invalidFieldPose("Botpose contains non-finite coordinates", timestamp,
                        ageMs, tagCount);
            }
            return new FieldPoseSnapshot(true, position.x, position.y, headingDegrees,
                    headingRadians, timestamp, ageMs, tagCount, "OK");
        } catch (RuntimeException exception) {
            return invalidFieldPose("Limelight read failed: " + exception.getClass().getSimpleName(),
                    Double.NaN, -1, 0);
        }
    }

    private static FieldPoseSnapshot invalidFieldPose(String reason, double timestamp,
                                                       long ageMs, int tagCount) {
        return new FieldPoseSnapshot(false, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                timestamp, ageMs, tagCount, reason);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight selected", pipelineLabel(selectedPipeline));
        int active = runningPipeline;
        telemetry.addData("Limelight running", active < 0 ? "Unavailable" : pipelineLabel(active));
        if (camera == null) {
            telemetry.addLine("Warning: Limelight missing from robot configuration");
        } else if (active >= 0 && active != selectedPipeline) {
            telemetry.addLine("Warning: running Limelight pipeline differs from selection");
        } else if (active < 0 && !switchAccepted) {
            telemetry.addLine("Warning: Limelight pipeline switch failed");
        }
        telemetry.addData("April Tags Detected", tagIds.isEmpty()
                ? "No april tags detected" : "April tags detected");
        telemetry.addData("Tag IDs", tagIds.isEmpty() ? "None" : tagIds);
        if (selectedPipeline != InitOpMode.PIPE_ANY_HIVE) {
            String quality = observation == null ? "No aligned cell measurement"
                    : observation.tip > 0 ? "Cell up" : "Cell down";
            telemetry.addData("Cell measurement", CAMERA_HEIGHT_IN > 0 ? quality : "Set camera height");
        }
        FiducialResult shown = target != null ? target : detected;
        if (shown != null) {
            telemetry.addData("Observed tag", shown.getFiducialId());
            telemetry.addData("tx", "%.1f deg", shown.getTargetXDegrees());
            telemetry.addData("ty", "%.1f deg", shown.getTargetYDegrees());
            double meters = distanceMeters(shown);
            if (Double.isFinite(meters) && meters > 0.0) {
                telemetry.addData("Distance", "%.2f m", meters);
            } else {
                telemetry.addData("Distance", "Unavailable");
            }
        } else {
            telemetry.addData("tx", "Unavailable");
            telemetry.addData("ty", "Unavailable");
            telemetry.addData("Distance", "Unavailable");
        }
    }

    private static double distanceMeters(FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null || pose.getPosition() == null) {
            return 0.0;
        }
        Position position = pose.getPosition().toUnit(DistanceUnit.METER);
        return Math.hypot(Math.hypot(position.x, position.y), position.z);
    }

    private static String pipelineLabel(int pipeline) {
        switch (pipeline) {
            case InitOpMode.PIPE_ANY_HIVE:
                return "Pipeline 0 AnyHive";
            case InitOpMode.PIPE_RED_HIVE:
                return "Pipeline 1 RedHive";
            case InitOpMode.PIPE_BLUE_HIVE:
                return "Pipeline 2 BlueHive";
            default:
                return "Pipeline " + pipeline + " (unknown)";
        }
    }

    public void stop() {
        if (statusPoller != null) {
            statusPoller.shutdownNow();
            statusPoller = null;
        }
        if (camera != null) {
            camera.stop();
        }
    }
}
