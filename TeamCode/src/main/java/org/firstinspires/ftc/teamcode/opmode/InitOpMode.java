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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ThreadPool;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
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
    protected static final double SHOOTER_START_RPM = 1700.0;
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
    private static final double TURRET_TRAVEL_LIMIT_DEGREES = 180.0;
    private static final int TURRET_POSITION_TOLERANCE_TICKS = 1;
    // Returning to the magnet aims this far past zero, in case the encoder drifted, and stops at the magnet.
    private static final double TURRET_RETURN_SEARCH_DEGREES = 15.0;
    private static final double TURRET_RETURN_ARRIVED_DEGREES = 2.0;
    // TeleOp backup when the turret was not zeroed: the gamepad 2 left stick turns it this fast at most.
    private static final double TURRET_MANUAL_MAX_DEGREES_PER_SECOND = 20.0;
    private static final double TURRET_MANUAL_STICK_DEADBAND = 0.1;
    // TeleOp manual aiming (G2 B): the G2 left stick turns the zeroed turret this fast at most.
    private static final double TURRET_MANUAL_AIM_MAX_DEGREES_PER_SECOND = 90.0;
    // TeleOp: passing the magnet re-zeroes the turret unless the encoder is already this close to zero.
    private static final double TURRET_REZERO_TOLERANCE_DEGREES = 1.0;
    // Leave room for the hub's position tolerance inside the travel limit in both directions.
    private static final int TURRET_MAX_TARGET_TICKS =
            (int) Math.floor(TURRET_TRAVEL_LIMIT_DEGREES * TURRET_TICKS_PER_DEGREE)
                    - TURRET_POSITION_TOLERANCE_TICKS;

    protected DcMotorEx intakeMotor;
    protected DcMotorEx transferMotor;
    protected DcMotorEx turretMotor;
    protected TouchSensor turretLimitSwitch;
    private boolean turretZeroedAtMagnet;
    // Set at the end of an auto whose turret was zeroed, so TeleOp can keep that zero. The turret encoder
    // keeps counting between OpModes, and this static lasts until the robot app restarts (power cycle).
    private static boolean turretZeroSavedByAuto;
    // TeleOp: the zero came from the auto rather than the magnet, so the magnet should still replace it.
    private boolean turretZeroFromAuto;
    private Limelight3A limelight;
    private int requestedPipeline;
    private ScheduledExecutorService limelightStatusPoller;
    private volatile int runningLimelightPipeline = PIPELINE_UNAVAILABLE;
    private int trackedTagId = -1;
    private double hiveDistanceMeters = Double.NaN;
    private final NavigableMap<Long, Integer> turretEncoderHistory = new TreeMap<>();
    private double lastTurretFrameTimestamp = Double.NaN;
    private long lastTurretFrameReceivedNanos;
    private boolean turretVelocityCommanded;
    private boolean turretManualControl;
    private boolean turretAutoTracking = true;
    private boolean turretManualAimMoving;
    // Starts true so a turret already on the magnet at start does not count as just reaching it.
    private boolean turretSwitchWasPressed = true;
    private int turretRezeroCount;
    private double lastTurretRezeroDegrees = Double.NaN;
    private int turretReturnTargetTicks;
    protected Servo flowerRampServo;
    protected Servo stopperServo;
    protected Servo lightLeft;
    protected Servo lightRight;
    protected static final double INDICATOR_RED_POSITION = 0.28;
    protected static final double INDICATOR_GREEN_POSITION = 0.50;
    public MecanumDrive drive;

    // Optional until installed and configured. Check for null before using it.
    protected DcMotorEx shooterMotor;
    // Never null; it does nothing when shooterMotor is missing. Call shooter.update() every loop.
    protected Shooter shooter;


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
        // The custom PIDF in Shooter sets the motor's mode and power from here on.
        shooter = new Shooter(shooterMotor, drive.voltageSensor);
        if (shooterMotor == null) {
            telemetry.addLine("Shooter motor failed to initialized");
        }

        // Based on the forward test; verify each name maps to the correct physical wheel.

        //System.out.println("Drive motors initialized");
        telemetry.addLine("Drive motors initialized");
        telemetry.update();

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
            zeroTurretIfAtMagnet();

            telemetry.addData("Turret zero", turretZeroFromAuto
                    ? "Saved from auto (the magnet will re-zero it)"
                    : turretZeroedAtMagnet
                    ? "Set at magnet (encoder = 0)"
                    : "Waiting for magnet position");
            telemetry.addData("Turret encoder (ticks)", sampleTurretEncoder());
            addLimelightPipelineTelemetry();
            telemetry.update();
            idle();
        }

        // Catch a switch that becomes active at the same time Start is pressed.
        if (!isStopRequested()) {
            zeroTurretIfAtMagnet();
        }

        if (!turretZeroedAtMagnet && !isStopRequested()) {
            telemetry.addLine("Turret was not zeroed: magnet was not detected during init");
            telemetry.update();
        }
    }

    /** A zero saved from auto counts as not yet set at the magnet, so the magnet replaces it. */
    private void zeroTurretIfAtMagnet() {
        if ((!turretZeroedAtMagnet || turretZeroFromAuto) && turretLimitSwitch.isPressed()) {
            resetTurretEncoderAtMagnet();
        }
    }

    /**
     * Autos: call when the auto ends (also when it is stopped). If the turret was zeroed, TeleOp keeps that
     * zero, so the turret does not have to stop exactly on the magnet at the end of auto.
     */
    protected void saveTurretZeroForTeleOp() {
        if (turretZeroedAtMagnet) {
            turretZeroSavedByAuto = true;
        }
    }

    /**
     * TeleOp: call after initializeTurretTracking() and before waitForTurretZeroAtMagnet(). Keeps the zero
     * an auto saved, so Limelight tracking works from the start even when the turret is not on the magnet.
     * The magnet still re-zeroes it, during INIT or whenever the turret passes it.
     */
    protected void useTurretZeroFromAuto() {
        if (!turretZeroSavedByAuto || turretZeroedAtMagnet) {
            return;
        }
        int ticks = turretMotor.getCurrentPosition();
        turretMotor.setPower(0.0);
        if (Math.abs(ticks) > TURRET_MAX_TARGET_TICKS + TURRET_RETURN_SEARCH_DEGREES * TURRET_TICKS_PER_DEGREE) {
            // Too far out to still be counting from the auto's zero (the hub probably reset), so take
            // wherever the turret is now as zero, which is about where the auto left it.
            turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            ticks = 0;
        }
        // Hold the turret where it is.
        turretMotor.setTargetPositionTolerance(TURRET_POSITION_TOLERANCE_TICKS);
        turretMotor.setTargetPosition(ticks);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        turretZeroedAtMagnet = true;
        turretZeroFromAuto = true;
        sampleTurretEncoder();
    }

    private void resetTurretEncoderAtMagnet() {
        turretZeroFromAuto = false;
        turretMotor.setPower(0.0);
        turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setTargetPositionTolerance(TURRET_POSITION_TOLERANCE_TICKS);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        turretZeroedAtMagnet = true;
        sampleTurretEncoder();
    }

    protected boolean isTurretHomed() {
        return turretZeroedAtMagnet;
    }

    protected void setTurretPositionDegrees(double clockwiseDegrees) {
        if (turretZeroedAtMagnet) {
            commandTurretPosition(boundTurretTarget(clockwiseDegrees * TURRET_TICKS_PER_DEGREE));
        }
    }

    /**
     * Starts turning the turret back to the magnet. It aims a little past zero (on the far side from where
     * it is now) so it still reaches the magnet if the encoder drifted. Call updateTurretReturnToMagnet()
     * every loop after this.
     */
    protected void startTurretReturnToMagnet() {
        if (turretZeroedAtMagnet) {
            double searchDegrees = turretMotor.getCurrentPosition() > 0
                    ? -TURRET_RETURN_SEARCH_DEGREES : TURRET_RETURN_SEARCH_DEGREES;
            turretReturnTargetTicks = boundTurretTarget(searchDegrees * TURRET_TICKS_PER_DEGREE);
            commandTurretPosition(turretReturnTargetTicks);
        }
    }

    /**
     * Stops the turret and sets the zero as soon as the magnet switch triggers, so the turret is left on
     * the magnet for the next OpMode. Returns true when finished. If it reaches the search target without
     * seeing the magnet, it goes back to encoder zero and leaves the zero unchanged.
     */
    protected boolean updateTurretReturnToMagnet() {
        if (!turretZeroedAtMagnet) {
            return true;
        }
        if (turretLimitSwitch.isPressed()) {
            resetTurretEncoderAtMagnet();
            turretVelocityCommanded = false;
            return true;
        }
        if (Math.abs(turretMotor.getCurrentPosition() - turretReturnTargetTicks)
                <= TURRET_RETURN_ARRIVED_DEGREES * TURRET_TICKS_PER_DEGREE) {
            commandTurretPosition(0);
            return true;
        }
        return false;
    }

    /**
     * TeleOp backup for when the turret was not zeroed during INIT: the stick turns the turret slowly
     * (right = clockwise). When the turret reaches the magnet the zero is set and Limelight tracking
     * takes over. Does nothing once the turret is zeroed. Call after updateTurretTracking().
     */
    protected void updateTurretManualBackup(double stickX) {
        if (turretZeroedAtMagnet) {
            return;
        }
        if (turretLimitSwitch.isPressed()) {
            resetTurretEncoderAtMagnet();
            turretManualControl = false;
            telemetry.addData("Turret", "Zero set at magnet. Tracking on.");
            return;
        }
        if (!turretManualControl) {
            turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            turretManualControl = true;
        }
        double stick = Math.abs(stickX) < TURRET_MANUAL_STICK_DEADBAND ? 0.0 : Range.clip(stickX, -1.0, 1.0);
        turretMotor.setVelocity(stick * TURRET_MANUAL_MAX_DEGREES_PER_SECOND * TURRET_TICKS_PER_DEGREE);
        telemetry.addData("Turret", "NOT ZEROED: G2 left stick turns it to the magnet");
    }

    protected LLResult getFreshLimelightResult() {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != requestedPipeline) {
            return null;
        }
        long ageMs = result.getStaleness();
        return ageMs >= 0 && ageMs <= MAX_RESULT_AGE_MS ? result : null;
    }

    protected void updateTurretTracking() {
        int currentTicks = sampleTurretEncoder();
        telemetry.addData("Turret encoder (ticks)", currentTicks);
        addLimelightPipelineTelemetry();
        FiducialResult target = null;
        StringBuilder tagIds = new StringBuilder();
        LLResult result = getFreshLimelightResult();
        if (result != null && result.isValid()) {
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
        hiveDistanceMeters = tagDistanceMeters(target);
        addTagDistanceTelemetry(hiveDistanceMeters);
        // In manual aiming the tag is still read (for the distance), but the stick moves the turret.
        if (turretAutoTracking) {
            commandTurret(result, tx, currentTicks);
        }
    }

    /** TeleOp: true lets the Limelight aim the turret; false hands it to updateTurretManualAim(). */
    protected void setTurretAutoTracking(boolean autoTracking) {
        if (autoTracking == turretAutoTracking) {
            return;
        }
        turretAutoTracking = autoTracking;
        turretManualAimMoving = false;
        stopTurretMotor();
    }

    protected boolean isTurretAutoTracking() {
        return turretAutoTracking;
    }

    /**
     * TeleOp manual aiming for a zeroed turret: the stick turns it (right = clockwise) no farther than the
     * travel limits, and it holds where it is when the stick is released. Does nothing while auto tracking,
     * or before the turret is zeroed (updateTurretManualBackup() handles that case).
     */
    protected void updateTurretManualAim(double stickX) {
        if (turretAutoTracking || !turretZeroedAtMagnet) {
            return;
        }
        double stick = Math.abs(stickX) < TURRET_MANUAL_STICK_DEADBAND ? 0.0 : Range.clip(stickX, -1.0, 1.0);
        if (stick != 0.0) {
            // Head for the travel limit in the stick's direction at a speed set by the stick.
            turretMotor.setTargetPosition(stick > 0.0 ? TURRET_MAX_TARGET_TICKS : -TURRET_MAX_TARGET_TICKS);
            turretMotor.setVelocity(Math.abs(stick) * TURRET_MANUAL_AIM_MAX_DEGREES_PER_SECOND
                    * TURRET_TICKS_PER_DEGREE);
            turretVelocityCommanded = true;
            turretManualAimMoving = true;
        } else if (turretManualAimMoving) {
            // Stick released: hold the turret where it is.
            commandTurretPosition(boundTurretTarget(turretMotor.getCurrentPosition()));
            turretManualAimMoving = false;
        }
    }

    /**
     * TeleOp: call every loop. Each time the turret swings onto the magnet switch, that spot becomes the
     * new zero, so encoder drift cannot build up during the match. Skipped when the encoder already reads
     * within TURRET_REZERO_TOLERANCE_DEGREES of zero there, to avoid stopping the turret for nothing.
     */
    protected void updateTurretMagnetRezero() {
        boolean pressed = turretLimitSwitch.isPressed();
        boolean justReachedMagnet = pressed && !turretSwitchWasPressed;
        turretSwitchWasPressed = pressed;
        if (justReachedMagnet && turretZeroedAtMagnet) {
            int oldTicks = turretMotor.getCurrentPosition();
            if (Math.abs(oldTicks) > TURRET_REZERO_TOLERANCE_DEGREES * TURRET_TICKS_PER_DEGREE) {
                // Move the saved encoder samples onto the new zero so Limelight tracking stays smooth.
                for (Map.Entry<Long, Integer> sample : turretEncoderHistory.entrySet()) {
                    sample.setValue(sample.getValue() - oldTicks);
                }
                resetTurretEncoderAtMagnet();
                turretVelocityCommanded = false;
                turretRezeroCount++;
                lastTurretRezeroDegrees = oldTicks / TURRET_TICKS_PER_DEGREE;
            }
        }
        if (turretRezeroCount == 0) {
            telemetry.addData("Turret magnet re-zeros", "0");
        } else {
            telemetry.addData("Turret magnet re-zeros", "%d (last was off by %.1f deg)",
                    turretRezeroCount, lastTurretRezeroDegrees);
        }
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
                telemetry.addData("Turret", "Not zeroed: tracking off until it reaches the magnet");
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
        int targetTicks = boundTurretTarget(requestedTicks);
        if (targetTicks == currentTicks) {
            stopTurretMotor();
            telemetry.addData("Turret", "Travel limit reached");
            return;
        }

        commandTurretPosition(targetTicks);
    }

    private int boundTurretTarget(double requestedTicks) {
        return (int) Math.round(Range.clip(requestedTicks,
                -TURRET_MAX_TARGET_TICKS, TURRET_MAX_TARGET_TICKS));
    }

    private void commandTurretPosition(int targetTicks) {
        // The bounded position controls direction and limits travel between OpMode loops.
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

    protected boolean isHiveTag(int id) {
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

    /**
     * Camera-to-tag distance in meters to the hive tag the turret tracked on the last
     * updateTurretTracking() call, or NaN if no hive tag was in view.
     */
    protected double getHiveDistanceMeters() {
        return hiveDistanceMeters;
    }

    private static double tagDistanceMeters(FiducialResult target) {
        Pose3D tagPose = target == null ? null : target.getTargetPoseCameraSpace();
        if (tagPose != null) {
            Position offset = tagPose.getPosition().toUnit(DistanceUnit.METER);
            double distance = Math.hypot(Math.hypot(offset.x, offset.y), offset.z);
            if (Double.isFinite(distance) && distance > 0.0) {
                return distance;
            }
        }
        return Double.NaN;
    }

    private void addTagDistanceTelemetry(double distance) {
        if (Double.isFinite(distance)) {
            telemetry.addData("Camera-to-tag distance (m)", "%.2f", distance);
        } else {
            telemetry.addData("Camera-to-tag distance (m)", "Unavailable");
        }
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
