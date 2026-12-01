package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
// import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ThreadPool;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;
// import org.firstinspires.ftc.teamcode.PIDConstants;

import java.io.PrintWriter;
import java.io.StringWriter;
import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * Shared hardware initialization for the robot OpModes.
 */
public abstract class InitOpMode extends LinearOpMode {



    protected static final double STOPPER_CLOSED_POSITION = 0.0;
    protected static final double STOPPER_OPEN_POSITION = 0.2;
    // Shooter shaft RPM; the 2:1 reduction means 2400 here commands 4800 motor RPM.
    protected static final double SHOOTER_START_RPM = 1800.0;
    protected static final double SHOOTER_RPM_STEP = 50.0;
    protected static final double SHOOTER_MIN_RPM = 250.0;
    protected static final long SHOOTER_RPM_SAMPLE_INTERVAL_NS = 1_000_000_000L;

    protected static final int PIPE_ANY_HIVE = 0;
    protected static final int PIPE_RED_HIVE = 1;
    protected static final int PIPE_BLUE_HIVE = 2;
    private static final int PIPELINE_UNAVAILABLE = -1;
    private static final String LIMELIGHT_NAME = "limelight";
    private static final long MAX_RESULT_AGE_MS = 100;
    private static final long TURRET_ENCODER_HISTORY_MS = 500;

    // Increasing turret encoder counts must move the camera to the robot's right.
    private static final DcMotor.Direction TURRET_MOTOR_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double MOTOR_OUTPUT_TICKS_PER_REV = 384.5;
    private static final double MOTOR_OUTPUT_RPM = 435.0;
    private static final double TURRET_TICKS_PER_DEGREE =
            MOTOR_OUTPUT_TICKS_PER_REV * TURRET_GEAR_RATIO / 360.0;
    private static final double TURRET_SPEED_FRACTION = 1.00;
    private static final int TURRET_MAX_TICKS_PER_SECOND = (int) Math.floor(
            TURRET_SPEED_FRACTION * MOTOR_OUTPUT_RPM * MOTOR_OUTPUT_TICKS_PER_REV / 60.0);
    private static final double TURRET_DEADBAND_DEGREES = 1.0;
    private static final double TURRET_TRAVEL_LIMIT_DEGREES = 135.0;
    private static final int TURRET_POSITION_TOLERANCE_TICKS = 1;
    // Leave room for the hub's position tolerance inside the travel limit in both directions.
    private static final int TURRET_MAX_TARGET_TICKS =
            (int) Math.floor(TURRET_TRAVEL_LIMIT_DEGREES * TURRET_TICKS_PER_DEGREE)
                    - TURRET_POSITION_TOLERANCE_TICKS;

    protected DcMotorEx intakeMotor;
    protected DcMotorEx transferMotor;
    protected DcMotorEx turretMotor;
    protected TouchSensor turretLimitSwitch;
    private boolean turretZeroedAtMagnet;
    private Limelight3A limelight;
    private int requestedPipeline;
    private ScheduledExecutorService limelightStatusPoller;
    private volatile int runningLimelightPipeline = PIPELINE_UNAVAILABLE;
    private int trackedTagId = -1;
    private final NavigableMap<Long, Integer> turretEncoderHistory = new TreeMap<>();
    private double lastTurretFrameTimestamp = Double.NaN;
    private long lastTurretFrameReceivedNanos;
    private boolean turretVelocityCommanded;
    protected Servo flowerRampServo;
    protected Servo stopperServo;
    protected Servo lightLeft;
    protected Servo lightRight;
    protected static final double INDICATOR_RED_POSITION = 0.28;
    protected static final double INDICATOR_GREEN_POSITION = 0.50;
    public MecanumDrive drive;

    // Optional until installed and configured. Check for null before using it.
    protected DcMotorEx shooterMotor;


    public void handleExpection(Exception e){
        StringWriter SW = new StringWriter();
        PrintWriter PW = new PrintWriter(SW);
        e.printStackTrace(PW);
        telemetry.addLine(PW.toString());
        telemetry.update();

    }


    protected void initialize() {
        stopperServo = hardwareMap.get(Servo.class, "stopperServo");
        stopperServo.setPosition(STOPPER_CLOSED_POSITION);

        // The goBILDA RGB Indicator Lights use standard servo PWM signals.
        lightLeft = hardwareMap.get(Servo.class, "lightLeft");
        lightRight = hardwareMap.get(Servo.class, "lightRight");
        lightLeft.setPosition(0.0);
        // The gate starts in its up position (stopper closed), so indicate red.
        lightRight.setPosition(INDICATOR_RED_POSITION);

        // Match the drive motor names used by Road Runner MecanumDrive.
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        intakeMotor = (DcMotorEx) hardwareMap.get(DcMotorEx.class, "intakeMotor");

        transferMotor = (DcMotorEx) hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setPower(0.0);
        transferMotor.setDirection(DcMotorEx.Direction.FORWARD);
        transferMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        turretMotor.setPower(0.0);

        // Configure the REV Magnetic Limit Switch as a REV Touch Sensor on Expansion Hub Digital 7.
        turretLimitSwitch = hardwareMap.get(TouchSensor.class, "turretLimitSwitch");

        // Configure Control Hub servo port 5 as "flowerRampServo".
        flowerRampServo = hardwareMap.get(Servo.class, "flowerRampServo");
        flowerRampServo.setPosition(0.5);

        shooterMotor = (DcMotorEx) hardwareMap.tryGet(DcMotorEx.class, "shooterMotor");
        if (shooterMotor != null) {
            shooterMotor.setPower(0.0);
            // Preserve encoder velocity control for PID tuning and TeleOp speed adjustment.
            shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            // Incoming PIDF override disabled to preserve the working shooter settings.
            // shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(PIDConstants.KP,PIDConstants.KI,PIDConstants.KD,PIDConstants.KF));
            shooterMotor.setVelocity(0.0);
        } else {
            telemetry.addLine("Shooter motor failed to initialized");
        }

        // Based on the forward test; verify each name maps to the correct physical wheel.

        //System.out.println("Drive motors initialized");
        telemetry.addLine("Drive motors initialized");
        telemetry.update();

    }

    /**
     * Immutable result of one explicitly requested Limelight field-pose read. Failure snapshots
     * carry a concise reason and NaN coordinates; successful coordinates remain the measured
     * botpose values and are never snapped to a tile center.
     */
    public static final class FieldPoseSnapshot {
        public final boolean valid;
        public final String failureReason;
        public final double xInches;
        public final double yInches;
        public final double headingDegrees;
        public final double frameTimestamp;
        public final int botposeTagCount;

        private FieldPoseSnapshot(boolean valid, String failureReason, double xInches,
                                  double yInches, double headingDegrees,
                                  double frameTimestamp, int botposeTagCount) {
            this.valid = valid;
            this.failureReason = failureReason;
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingDegrees = headingDegrees;
            this.frameTimestamp = frameTimestamp;
            this.botposeTagCount = botposeTagCount;
        }

        private static FieldPoseSnapshot failure(String reason) {
            return new FieldPoseSnapshot(false, reason, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, 0);
        }
    }

    /**
     * Reads the camera exactly once when called. The calibration OpMode calls this only on the
     * driver's capture button, so its normal control loop does not continuously consume vision.
     */
    protected final FieldPoseSnapshot readFieldPoseSnapshot() {
        if (limelight == null) {
            return FieldPoseSnapshot.failure("Limelight is not configured as " + LIMELIGHT_NAME);
        }

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            return FieldPoseSnapshot.failure("No Limelight result available");
        }
        if (!result.isValid()) {
            return FieldPoseSnapshot.failure("Limelight result is not valid");
        }
        if (result.getPipelineIndex() != requestedPipeline) {
            return FieldPoseSnapshot.failure("Result pipeline does not match selected pipeline");
        }
        long ageMs = result.getStaleness();
        if (ageMs < 0 || ageMs > MAX_RESULT_AGE_MS) {
            return FieldPoseSnapshot.failure("Limelight result is stale (" + ageMs + " ms)");
        }
        int tagCount = result.getBotposeTagCount();
        if (tagCount < 1) {
            return FieldPoseSnapshot.failure("Botpose has no contributing tags");
        }
        Pose3D botpose = result.getBotpose();
        if (botpose == null) {
            return FieldPoseSnapshot.failure("Botpose is unavailable");
        }
        double frameTimestamp = result.getTimestamp();
        Position position = botpose.getPosition().toUnit(DistanceUnit.INCH);
        double headingDegrees = botpose.getOrientation().getYaw(AngleUnit.DEGREES);
        if (!Double.isFinite(frameTimestamp) || frameTimestamp <= 0.0
                || !Double.isFinite(position.x) || !Double.isFinite(position.y)
                || !Double.isFinite(headingDegrees)) {
            return FieldPoseSnapshot.failure("Botpose contains non-finite pose or timestamp data");
        }
        return new FieldPoseSnapshot(true, "", position.x, position.y, headingDegrees,
                frameTimestamp, tagCount);
    }

    protected void initializeTurretTracking(int pipeline) {
        requestedPipeline = pipeline;
        turretMotor.setDirection(TURRET_MOTOR_DIRECTION);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight == null) {
            return;
        }

        limelight.setPollRateHz(100);
        requestLimelightPipeline();
        limelight.start();

        // Check for confirmation and retry over HTTP off the driver-controls thread.
        limelightStatusPoller = ThreadPool.newScheduledExecutor(1, "Limelight status");
        limelightStatusPoller.scheduleWithFixedDelay(new Runnable() {
            @Override
            public void run() {
                refreshLimelightPipeline();
            }
        }, 250, 1000, TimeUnit.MILLISECONDS);
    }

    private void refreshLimelightPipeline() {
        LLStatus status = limelight.getStatus();
        // The SDK returns a blank status object if the camera fails to respond.
        int runningPipeline = status == null || status.getPipelineType().isEmpty()
                ? PIPELINE_UNAVAILABLE : status.getPipelineIndex();
        runningLimelightPipeline = runningPipeline;
        if (runningPipeline != requestedPipeline) {
            requestLimelightPipeline();
        }
    }

    private void requestLimelightPipeline() {
        // Serialize a pending switch with the Limelight SDK's synchronized stop().
        synchronized (limelight) {
            if (!isStopRequested()) {
                limelight.pipelineSwitch(requestedPipeline);
            }
        }
    }

    /**
     * Watches for the turret's magnetic home position during the OpMode init period.
     * The turret should be positioned at the magnet before the match starts.
     */
    protected void waitForTurretZeroAtMagnet() {
        while (!isStarted() && !isStopRequested()) {
            if (!turretZeroedAtMagnet && turretLimitSwitch.isPressed()) {
                resetTurretEncoderAtMagnet();
            }

            telemetry.addData("Turret zero", turretZeroedAtMagnet
                    ? "Set at magnet (encoder = 0)"
                    : "Waiting for magnet position");
            telemetry.addData("Turret encoder (ticks)", sampleTurretEncoder());
            addLimelightPipelineTelemetry();
            telemetry.update();
            idle();
        }

        // Catch a switch that becomes active at the same time Start is pressed.
        if (!turretZeroedAtMagnet && !isStopRequested() && turretLimitSwitch.isPressed()) {
            resetTurretEncoderAtMagnet();
        }

        if (!turretZeroedAtMagnet && !isStopRequested()) {
            telemetry.addLine("Turret was not zeroed: magnet was not detected during init");
            telemetry.update();
        }
    }

    private void resetTurretEncoderAtMagnet() {
        turretMotor.setPower(0.0);
        turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setTargetPositionTolerance(TURRET_POSITION_TOLERANCE_TICKS);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        turretZeroedAtMagnet = true;
        sampleTurretEncoder();
    }

    protected void updateTurretTracking() {
        int currentTicks = sampleTurretEncoder();
        telemetry.addData("Turret encoder (ticks)", currentTicks);
        addLimelightPipelineTelemetry();
        FiducialResult target = null;
        StringBuilder tagIds = new StringBuilder();
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result != null && result.isValid() && result.getStaleness() <= MAX_RESULT_AGE_MS
                && result.getPipelineIndex() == requestedPipeline) {
            for (FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (!isHiveTag(id)) {
                    telemetry.addData("Warning: unexpected tag ID", id);
                    continue;
                }
                if (tagIds.length() > 0) {
                    tagIds.append(", ");
                }
                tagIds.append(id);

                // Keep the current tag in view when possible, or pick the largest new tag.
                if (Double.isFinite(tag.getTargetXDegrees())
                        && (target == null || id == trackedTagId
                        || (target.getFiducialId() != trackedTagId
                        && tag.getTargetArea() > target.getTargetArea()))) {
                    target = tag;
                }
            }
        }

        boolean tagSeen = tagIds.length() > 0;
        telemetry.addData("Tag seen", tagSeen ? "Yes" : "No");
        telemetry.addData("Tag IDs", tagSeen ? tagIds.toString() : "None");

        trackedTagId = target == null ? -1 : target.getFiducialId();
        double tx = target == null ? Double.NaN : target.getTargetXDegrees();
        double ty = target == null ? Double.NaN : target.getTargetYDegrees();
        telemetry.addData("Tracking tag", target == null ? "None" : String.valueOf(trackedTagId));
        addTagAngleTelemetry("tx (deg)", tx);
        addTagAngleTelemetry("ty (deg)", ty);
        addTagDistanceTelemetry(target);
        commandTurret(result, tx, currentTicks);
    }

    private int sampleTurretEncoder() {
        int ticks = turretMotor.getCurrentPosition();
        if (turretZeroedAtMagnet) {
            long nowNanos = System.nanoTime();
            turretEncoderHistory.put(nowNanos, ticks);
            turretEncoderHistory.headMap(
                    nowNanos - TimeUnit.MILLISECONDS.toNanos(TURRET_ENCODER_HISTORY_MS), false).clear();
        }
        return ticks;
    }

    /**
     * Returns the current turret angle measured from the teammate's magnet-established encoder
     * zero. This is read-only: it never runs the Limelight tracking loop or commands the turret.
     */
    protected final double getTurretAngleDegrees() {
        if (turretMotor == null || !turretZeroedAtMagnet
                || !Double.isFinite(TURRET_TICKS_PER_DEGREE) || TURRET_TICKS_PER_DEGREE <= 0.0) {
            return Double.NaN;
        }
        return sampleTurretEncoder() / TURRET_TICKS_PER_DEGREE;
    }

    private double turretTicksAt(long captureTimeNanos) {
        Map.Entry<Long, Integer> before = turretEncoderHistory.floorEntry(captureTimeNanos);
        if (before == null) {
            return Double.NaN;
        }
        Map.Entry<Long, Integer> after = turretEncoderHistory.higherEntry(before.getKey());
        if (after == null) {
            return before.getValue();
        }

        double fraction = (double) (captureTimeNanos - before.getKey())
                / (after.getKey() - before.getKey());
        return before.getValue() + fraction * ((double) after.getValue() - before.getValue());
    }

    private void commandTurret(LLResult result, double tx, int currentTicks) {
        if (!turretZeroedAtMagnet || result == null || !Double.isFinite(tx)) {
            stopTurretMotor();
            if (!turretZeroedAtMagnet) {
                telemetry.addData("Turret", "Place at magnet during INIT to enable tracking");
            }
            return;
        }

        double frameTimestamp = result.getTimestamp();
        long resultAgeMs = result.getStaleness();
        long nowNanos = System.nanoTime();
        if (!Double.isFinite(frameTimestamp) || frameTimestamp <= 0.0) {
            stopTurretMotor();
            telemetry.addData("Turret", "Limelight frame timestamp unavailable");
            return;
        }
        if (resultAgeMs < 0 || resultAgeMs > MAX_RESULT_AGE_MS) {
            stopTurretMotor();
            return;
        }
        if (frameTimestamp == lastTurretFrameTimestamp) {
            // A new HTTP response can still contain the same camera frame.
            if (nowNanos - lastTurretFrameReceivedNanos > TimeUnit.MILLISECONDS.toNanos(MAX_RESULT_AGE_MS)) {
                stopTurretMotor();
                telemetry.addData("Turret", "Waiting for a new Limelight frame");
            }
            return;
        }
        lastTurretFrameTimestamp = frameTimestamp;
        lastTurretFrameReceivedNanos = nowNanos - TimeUnit.MILLISECONDS.toNanos(resultAgeMs);

        // Estimate capture time in the same clock used for the encoder samples.
        double cameraLatencyMs = result.getCaptureLatency() + result.getTargetingLatency();
        if (!Double.isFinite(cameraLatencyMs) || cameraLatencyMs < 0.0
                || cameraLatencyMs + resultAgeMs > TURRET_ENCODER_HISTORY_MS) {
            stopTurretMotor();
            return;
        }
        long captureTimeNanos = lastTurretFrameReceivedNanos - Math.round(cameraLatencyMs * 1_000_000.0);
        double captureTicks = turretTicksAt(captureTimeNanos);
        if (!Double.isFinite(captureTicks)) {
            stopTurretMotor();
            return;
        }

        double requestedTicks = captureTicks + tx * TURRET_TICKS_PER_DEGREE;
        if (Math.abs(requestedTicks - currentTicks) <= TURRET_DEADBAND_DEGREES * TURRET_TICKS_PER_DEGREE) {
            stopTurretMotor();
            return;
        }
        int targetTicks = (int) Math.round(Range.clip(requestedTicks,
                -TURRET_MAX_TARGET_TICKS, TURRET_MAX_TARGET_TICKS));
        if (targetTicks == currentTicks) {
            stopTurretMotor();
            telemetry.addData("Turret", "Travel limit reached");
            return;
        }

        // The bounded position controls direction and limits travel even between driver loops.
        turretVelocityCommanded = true;
        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setVelocity(TURRET_MAX_TICKS_PER_SECOND);
    }

    protected void stopTurretMotor() {
        if (turretVelocityCommanded) {
            // Clear the hub's velocity target through the same API that set it.
            turretMotor.setVelocity(0.0);
            turretVelocityCommanded = false;
        }
    }

    protected void stopTurretTracking() {
        try {
            stopTurretMotor();
        } finally {
            if (limelightStatusPoller != null) {
                limelightStatusPoller.shutdownNow();
            }
            if (limelight != null) {
                limelight.stop();
            }
        }
    }

    private boolean isHiveTag(int id) {
        switch (requestedPipeline) {
            case PIPE_ANY_HIVE:
                return true;
            case PIPE_RED_HIVE:
                return id >= 30 && id <= 37;
            case PIPE_BLUE_HIVE:
                return id >= 38 && id <= 45;
            default:
                return false;
        }
    }

    private void addTagAngleTelemetry(String caption, double degrees) {
        if (Double.isFinite(degrees)) {
            telemetry.addData(caption, "%.2f", degrees);
        } else {
            telemetry.addData(caption, "Unavailable");
        }
    }

    private void addTagDistanceTelemetry(FiducialResult target) {
        Pose3D tagPose = target == null ? null : target.getTargetPoseCameraSpace();
        if (tagPose != null) {
            Position offset = tagPose.getPosition().toUnit(DistanceUnit.METER);
            double distance = Math.hypot(Math.hypot(offset.x, offset.y), offset.z);
            if (Double.isFinite(distance) && distance > 0.0) {
                telemetry.addData("Camera-to-tag distance (m)", "%.2f", distance);
                return;
            }
        }
        telemetry.addData("Camera-to-tag distance (m)", "Unavailable");
    }

    private void addLimelightPipelineTelemetry() {
        telemetry.addData("Pipeline picked", "%d %s", requestedPipeline, pipelineName(requestedPipeline));
        if (limelight == null) {
            telemetry.addData("Pipeline running", "Configure Limelight3A as " + LIMELIGHT_NAME);
            return;
        }
        int runningPipeline = runningLimelightPipeline;
        if (runningPipeline == PIPELINE_UNAVAILABLE) {
            telemetry.addData("Pipeline running", "Waiting for Limelight response (retrying)");
            return;
        }
        telemetry.addData("Pipeline running", "%d %s", runningPipeline, pipelineName(runningPipeline));
        if (runningPipeline != requestedPipeline) {
            telemetry.addLine("Warning: Limelight pipeline mismatch. Retrying the selected pipeline.");
        }
    }

    private static String pipelineName(int pipeline) {
        switch (pipeline) {
            case PIPE_ANY_HIVE:
                return "AnyHive";
            case PIPE_RED_HIVE:
                return "RedHive";
            case PIPE_BLUE_HIVE:
                return "BlueHive";
            default:
                return "Unknown";
        }
    }
}
