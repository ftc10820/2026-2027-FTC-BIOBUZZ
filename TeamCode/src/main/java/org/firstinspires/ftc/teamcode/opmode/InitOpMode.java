package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
// import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ThreadPool;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
// import org.firstinspires.ftc.teamcode.PIDConstants;

import java.io.PrintWriter;
import java.io.StringWriter;
import java.util.ArrayDeque;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * Shared hardware initialization for the robot OpModes.
 *
 * Its public static value (SIDE_AIM_IN) can be changed live from FTC Dashboard under "TurretAim".
 */
@Config("TurretAim")
public abstract class InitOpMode extends LinearOpMode {

    /** Selects the HIVE for aiming and the default TeleOp start pose. */
    protected enum Alliance {
        RED, BLUE
    }

    protected static final double STOPPER_CLOSED_POSITION = 0.0;
    protected static final double STOPPER_OPEN_POSITION = 0.2;
    // The gate is up when closed (0.0) and down when open (0.2). For a flower intake in the autos it comes all the
    // way up.
    protected static final double STOPPER_FLOWER_POSITION = 0.0;
    // Shooter shaft RPM; the 2:1 reduction means 2400 here commands 4800 motor RPM.
    protected static final double SHOOTER_START_RPM = 1700.0;
    // TeleOp auto speed while the Limelight sees no hive tag.
    protected static final double SHOOTER_NO_TAG_RPM = 1750.0;
    protected static final double SHOOTER_RPM_STEP = 50.0;
    protected static final double SHOOTER_MIN_RPM = 250.0;
    protected static final long SHOOTER_RPM_SAMPLE_INTERVAL_NS = 1_000_000_000L;

    // HIVE pipelines for TeleOp aiming and shooter distance, and for autos that check the hive.
    protected static final int PIPE_ANY_HIVE = 0;
    protected static final int PIPE_RED_HIVE = 1;
    protected static final int PIPE_BLUE_HIVE = 2;
    private static final int PIPELINE_UNAVAILABLE = -1;
    private static final String LIMELIGHT_NAME = "limelight";
    private static final long MAX_RESULT_AGE_MS = 100;
    // The Limelight counts as unplugged after not answering for this long, so one missed reply does not flicker.
    private static final long LIMELIGHT_LOST_MS = 1000;

    // The magnet is zero. Positive turret angles turn counterclockwise from the robot's forward direction.
    private static final double TURRET_DEGREES_PER_CCW_DEGREE = 1.0;
    private static final DcMotor.Direction TURRET_MOTOR_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double MOTOR_OUTPUT_TICKS_PER_REV = 384.5;
    private static final double MOTOR_OUTPUT_RPM = 435.0;
    private static final double TURRET_TICKS_PER_DEGREE =
            MOTOR_OUTPUT_TICKS_PER_REV * TURRET_GEAR_RATIO / 360.0;
    private static final double TURRET_SPEED_FRACTION = 1.00;
    private static final int TURRET_MAX_TICKS_PER_SECOND = (int) Math.floor(
            TURRET_SPEED_FRACTION * MOTOR_OUTPUT_RPM * MOTOR_OUTPUT_TICKS_PER_REV / 60.0);
    // The turret never goes more than 180 degrees either way from its zero (the magnet, where it starts). Every
    // turret command is held inside this. In TeleOp the zero moves to the magnet each time the turret passes it.
    private static final double TURRET_TRAVEL_LIMIT_DEGREES = 180.0;
    private static final int TURRET_POSITION_TOLERANCE_TICKS = 1;
    // Returning to the magnet aims this far past zero, in case the encoder drifted, and stops at the magnet.
    private static final double TURRET_RETURN_SEARCH_DEGREES = 15.0;
    private static final double TURRET_RETURN_ARRIVED_DEGREES = 2.0;
    // The magnet only sets a new zero while the turret turns slower than this. In a fast swing (up to about 950
    // degrees per second, when the hive passes behind the robot) the turret is tens of degrees past the magnet by
    // the time the loop sees the switch and resets the encoder, which would put the zero that far off.
    private static final double TURRET_REZERO_MAX_DEGREES_PER_SECOND = 60.0;
    // TeleOp backup when the turret was not zeroed: the gamepad 2 left stick turns it this fast at most.
    private static final double TURRET_MANUAL_MAX_DEGREES_PER_SECOND = 20.0;
    private static final double TURRET_MANUAL_STICK_DEADBAND = 0.1;
    // TeleOp manual aiming (G2 B): the G2 left stick turns the zeroed turret this fast at most.
    private static final double TURRET_MANUAL_AIM_MAX_DEGREES_PER_SECOND = 90.0;
    // Leave room for the hub's position tolerance inside the travel limit in both directions.
    private static final int TURRET_MAX_TARGET_TICKS =
            (int) Math.floor(TURRET_TRAVEL_LIMIT_DEGREES * TURRET_TICKS_PER_DEGREE)
                    - TURRET_POSITION_TOLERANCE_TICKS;
    // Odometry aiming: when the hive is right behind the robot, the turret can reach it either way round. The
    // turret stays at the travel limit on the side it is on until the hive is this far past that limit, so it
    // does not swing a full turn back and forth.
    private static final double TURRET_WRAP_HYSTERESIS_DEGREES = 5.0;
    // Where the turret turns on the robot, measured from the robot point the odometry pose follows (inches
    // forward and to the left). 0 and 0 mean the turret turns about that point.
    private static final double TURRET_FORWARD_OFFSET_IN = 0.0;
    private static final double TURRET_LEFT_OFFSET_IN = 0.0;

    // HIVE geometry from the BIOBUZZ Competition Manual (section 9.6, Figures 9-2, 9-9 and 9-10), in the field
    // coordinates Road Runner uses here, which are the official FTC ones: origin at the field center, +X toward
    // the audience, +Y toward the blue ALLIANCE AREA, in inches. The autos use the same coordinates.
    // - The HIVE frame is centered on the field, and the two HIVES are 25.5 in apart center to center: the red
    //   HIVE's CELLS are centered at y = -12.75 (toward the red wall) and the blue HIVE's at y = +12.75.
    // - Each HIVE pivots at x = 0, 43.95 in above the TILES, with one CELL toward the audience (+X) and one
    //   toward the far wall (-X). The CELLS' outer ends are 42.91 in apart, so each CELL's front is 21.455 in
    //   from the pivot along the HIVE. In the up position the HIVE is tipped 30 degrees.
    private static final double HIVE_CELL_Y = 12.75;
    // The turret aims at the CELL on the robot's half of the field (+X: audience CELL, -X: far CELL). The
    // turret must be this far past the center line (x = 0) before the aim switches to the other CELL, so it
    // does not flip back and forth while the robot is near the line.
    private static final double CELL_SWITCH_HYSTERESIS_IN = 3.0;
    // The first of the 4 AprilTags on each CELL (manual section 9.9).
    private static final int RED_FAR_CELL_FIRST_TAG = 30;
    private static final int RED_AUDIENCE_CELL_FIRST_TAG = 34;
    private static final int BLUE_AUDIENCE_CELL_FIRST_TAG = 38;
    private static final int BLUE_FAR_CELL_FIRST_TAG = 42;
    // The Limelight measures the odometry's aim error at the middle of the aimed CELL's 4 AprilTags (halfway
    // between the middle 2), with the CELL in the up position. Each CELL's tags sit in a row across the CELL's
    // bottom, 7.19 in back from its front (manual Figure 9-15; the SDK tag library agrees). With the HIVE tipped
    // 30 degrees that row is 12.35 in from the pivot along X, so the tags' middle is at x = +/-12.35,
    // y = -/+12.75. Along the row the tags are 2.75 in and 6.5 in either side of the middle. Along +Y the audience
    // CELLS' tags run first ID to last (34-37, 38-41) and the far CELLS' tags run last to first (33-30, 45-42), as
    // in manual Figure 9-17.
    private static final double UP_CELL_TAG_ROW_X = 12.35;
    private static final double[] TAG_ROW_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    // Side aim: how the aim shifts when the robot is off to one side of the HIVE. The turret aims at a point this
    // far (in) deeper into the CELL than the tags' middle (along the HIVE, toward its pivot). Straight in front of
    // the CELL that point is in line with the tags, so the aim does not change. The farther the robot is to the
    // side, the more it shifts: at the HIVE by about SIDE_AIM_IN x sin(angle off the CELL's line). Positive values
    // aim toward the edge of the CELL's opening nearer the robot (from the right of the HIVE, farther right),
    // negative values toward the farther edge, and 0 at the tags' middle. Tune it with stationary shots from a
    // corner: balls going over the far edge mean raise it, balls going to the near side mean lower it.
    // On the robot, -3.45 went just over the far edge (2026-12-20), and 3.0 and then 1.5 aimed too far toward the
    // near side (2026-12-24). -2.5 is between them and is not tested yet.
    public static double SIDE_AIM_IN = -2.5;

    // The Limelight tracks the tag cluster center when visible. Odometry carries the aim between
    // frames and supplies the target when the camera loses sight of the cluster.
    // The Limelight turns with the turret, this far in front of the turret's turning point (inches), centered
    // side to side and pointing the same way as the shooter.
    private static final double LIMELIGHT_FORWARD_OFFSET_IN = 6.0;
    // Turret degrees to add per degree of Limelight tx to point the camera at a tag. +1 is what the old
    // Limelight turret tracking used on this robot. If corrections push the aim the wrong way, use -1.0.
    private static final double LIMELIGHT_TX_TO_TURRET_DEGREES = 1.0;
    // Each Limelight measurement moves the correction part way toward it, so it settles in about this long
    // and one bad frame cannot jerk the turret.
    private static final double AIM_CORRECTION_SMOOTHING_S = 0.25;
    private static final double AIM_CORRECTION_MAX_STEP_S = 0.1;
    // With no tags in view, the correction is kept this long, then fades to zero over AIM_CORRECTION_FADE_S.
    private static final double AIM_CORRECTION_HOLD_S = 2.0;
    private static final double AIM_CORRECTION_FADE_S = 1.0;
    // How long a history of camera positions to keep, to match each Limelight frame to the moment it was taken.
    private static final long CAMERA_HISTORY_NS = 500_000_000L;

    // TeleOp start pose when no auto ran: red at (61, -17) with the robot's right side facing the hive, which
    // means facing the red wall (-Y). Blue is the red pose turned 180 degrees about the field center, like the
    // blue autos (manual section 9.3): (-61, 17) facing the blue wall (+Y), right side toward the hive.
    private static final Pose2d RED_TELEOP_DEFAULT_START = new Pose2d(61, -17, Math.toRadians(-90));
    private static final Pose2d BLUE_TELEOP_DEFAULT_START = new Pose2d(-61, 17, Math.toRadians(90));

    // TeleOp odometry reset spots: park the robot on one and press the G1 D-pad to set the odometry to it.
    // Red D-pad right: (36, -61) facing +Y, toward the side of the hive.
    // Red D-pad left: (-61, -36) facing +X, toward the opening of the hive's far CELL.
    // Blue uses the red spots turned 180 degrees about the field center.
    private static final Pose2d RED_RESET_DPAD_RIGHT = new Pose2d(36, -61, Math.toRadians(90));
    private static final Pose2d RED_RESET_DPAD_LEFT = new Pose2d(-61, -36, Math.toRadians(0));
    private static final Pose2d BLUE_RESET_DPAD_RIGHT = new Pose2d(-36, 61, Math.toRadians(-90));
    private static final Pose2d BLUE_RESET_DPAD_LEFT = new Pose2d(61, 36, Math.toRadians(180));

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
    private boolean limelightRequested;
    private int requestedPipeline = PIPELINE_UNAVAILABLE;
    private ScheduledExecutorService limelightStatusPoller;
    private volatile int runningLimelightPipeline = PIPELINE_UNAVAILABLE;
    private int distanceTagId = -1;
    private double hiveDistanceMeters = Double.NaN;
    // From updateTurretOdometryAim(): odometry distance from the turret to the aimed CELL's tags.
    private double odometryHiveDistanceMeters = Double.NaN;
    private boolean turretVelocityCommanded;
    private int commandedTurretTicks;
    private boolean turretManualControl;
    // TeleOp backup before the turret is zeroed: the encoder reading when TeleOp started, which the travel
    // limits are counted from until the turret reaches the magnet.
    private int turretBackupStartTicks;
    private boolean turretAutoTracking = true;
    private boolean turretManualAimMoving;
    // Starts true so a turret already on the magnet at start does not count as just reaching it.
    private boolean turretSwitchWasPressed = true;
    private int turretRezeroCount;
    private int turretFastMagnetPasses;
    private double lastTurretRezeroDegrees = Double.NaN;
    private int turretReturnTargetTicks;

    // The odometry pose an auto ended at, for the next TeleOp. Like turretZeroSavedByAuto, it lasts until the
    // robot app restarts (power cycle).
    private static volatile AutoEndPose autoEndPose;
    // TeleOp odometry and aiming.
    private static final double DRIVE_STICK_DEADBAND = 0.05;
    private static final double TELEOP_DRIVE_POWER_SCALE = 1.00;
    private final TeleOpPoseHold teleOpPoseHold = new TeleOpPoseHold();
    private boolean teleOpOdometry;
    private Alliance alliance = Alliance.RED;
    private boolean aimAtAudienceCell;
    private boolean resetDpadRightWasPressed;
    private boolean resetDpadLeftWasPressed;
    // Limelight aim correction, in turret degrees.
    private final ArrayDeque<CameraSample> cameraHistory = new ArrayDeque<>();
    private boolean hasAimCorrection;
    private double aimCorrectionDegrees;
    private long lastAimCorrectionNanos;
    private double lastCorrectionFrameTimestamp = Double.NaN;
    // The CELL the turret aims at, from updateTurretOdometryAim(). updateHiveDistance() shows it on one line
    // with whether a hive tag is in view.
    private String aimingAtText;
    private double turretAimDegrees = Double.NaN;

    protected Servo flowerRampServo;
    protected Servo stopperServo;
    protected Servo lightLeft;
    protected Servo lightRight;
    protected static final double INDICATOR_RED_POSITION = 0.28;
    protected static final double INDICATOR_GREEN_POSITION = 0.50;
    private static final double SHOOT_READY_RPM_TOLERANCE = 50.0;
    private static final double SHOOT_READY_AIM_TOLERANCE_DEGREES = 5.0;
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
        lightLeft.setPosition(INDICATOR_RED_POSITION);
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

    /** Sets up the turret motor. Call once, after initialize(). */
    protected void initializeTurret() {
        turretMotor.setDirection(TURRET_MOTOR_DIRECTION);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Starts the Limelight on a hive pipeline for the OpMode to read.
     * Does nothing more if no Limelight is configured.
     */
    protected void startHiveLimelight(Alliance hiveAlliance) {
        alliance = hiveAlliance;
        requestedPipeline = alliance == Alliance.RED ? PIPE_RED_HIVE : PIPE_BLUE_HIVE;
        limelightRequested = true;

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
     * In TeleOp it also shows the odometry start pose (see initializeTeleOpOdometry()).
     */
    protected void waitForTurretZeroAtMagnet() {
        while (!isStarted() && !isStopRequested()) {
            zeroTurretIfAtMagnet();

            if (teleOpOdometry) {
                addTeleOpStartPoseTelemetry();
            }
            telemetry.addData("Turret zero", turretZeroFromAuto
                    ? "Saved from auto (the magnet will re-zero it)"
                    : turretZeroedAtMagnet
                    ? "Set at magnet (encoder = 0)"
                    : "Waiting for magnet position");
            telemetry.addData("Turret encoder (ticks)", turretMotor.getCurrentPosition());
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
     * TeleOp: call after initializeTurret() and before waitForTurretZeroAtMagnet(). Keeps the zero an auto
     * saved, so odometry aiming works from the start even when the turret is not on the magnet.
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
    }

    private void resetTurretEncoderAtMagnet() {
        turretZeroFromAuto = false;
        turretMotor.setPower(0.0);
        turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setTargetPositionTolerance(TURRET_POSITION_TOLERANCE_TICKS);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        turretZeroedAtMagnet = true;
    }

    protected boolean isTurretHomed() {
        return turretZeroedAtMagnet;
    }

    /**
     * Turns the zeroed turret to this angle from forward, in degrees. Positive is counterclockwise; see
     * TURRET_DEGREES_PER_CCW_DEGREE.
     */
    protected void setTurretPositionDegrees(double degrees) {
        if (turretZeroedAtMagnet) {
            commandTurretPosition(boundTurretTarget(degrees * TURRET_TICKS_PER_DEGREE));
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
     * seeing the magnet, or passes the magnet too fast to set the zero there, it goes back to encoder zero and
     * leaves the zero unchanged.
     */
    protected boolean updateTurretReturnToMagnet() {
        if (!turretZeroedAtMagnet) {
            return true;
        }
        if (turretLimitSwitch.isPressed()) {
            if (isTurretSlowEnoughToRezero()) {
                resetTurretEncoderAtMagnet();
                turretVelocityCommanded = false;
            } else {
                commandTurretPosition(0);
            }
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
     * (stick right = positive turret degrees), no more than 180 degrees either way from where it was when
     * TeleOp started. When the turret reaches the magnet the zero is set and odometry aiming takes over.
     * Does nothing once the turret is zeroed. Call after updateTurretOdometryAim().
     */
    protected void updateTurretManualBackup(double stickX) {
        if (turretZeroedAtMagnet) {
            return;
        }
        if (turretLimitSwitch.isPressed()) {
            resetTurretEncoderAtMagnet();
            turretManualControl = false;
            turretVelocityCommanded = false;
            telemetry.addData("Turret", "Zero set at magnet. Odometry aiming on.");
            return;
        }
        if (!turretManualControl) {
            // The first TeleOp loop: the limits count from here until the turret reaches the magnet.
            turretBackupStartTicks = turretMotor.getCurrentPosition();
            turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            turretManualControl = true;
        }
        double stick = Math.abs(stickX) < TURRET_MANUAL_STICK_DEADBAND ? 0.0 : Range.clip(stickX, -1.0, 1.0);
        int ticksFromStart = turretMotor.getCurrentPosition() - turretBackupStartTicks;
        boolean atLimit = (stick > 0.0 && ticksFromStart >= TURRET_MAX_TARGET_TICKS)
                || (stick < 0.0 && ticksFromStart <= -TURRET_MAX_TARGET_TICKS);
        if (atLimit) {
            stick = 0.0;
        }
        turretMotor.setVelocity(stick * TURRET_MANUAL_MAX_DEGREES_PER_SECOND * TURRET_TICKS_PER_DEGREE);
        telemetry.addData("Turret", atLimit
                ? "NOT ZEROED: 180 deg limit reached, turn the other way to find the magnet"
                : "NOT ZEROED: G2 left stick turns it to the magnet");
    }

    protected LLResult getFreshLimelightResult() {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != requestedPipeline) {
            return null;
        }
        long ageMs = result.getStaleness();
        return ageMs >= 0 && ageMs <= MAX_RESULT_AGE_MS ? result : null;
    }

    /**
     * Autos: call during INIT, before anything can fail. A new auto makes an earlier auto's end pose out of
     * date, even if this auto never starts.
     */
    protected static void clearAutoEndPose() {
        autoEndPose = null;
    }

    /**
     * Autos: saves the current odometry pose for the next TeleOp, replacing the one saved before. Autos call it
     * every 0.1 s while running and once more when they end, but only after the start pose is set, so the
     * odometry is on the field. It does not read the hardware; call drive.updatePoseEstimate() first.
     */
    protected void saveAutoEndPoseForTeleOp(String autoName) {
        autoEndPose = new AutoEndPose(drive.localizer.getPose(), autoName);
    }

    /**
     * TeleOp: call during INIT, before waitForTurretZeroAtMagnet(). If an auto saved a final pose, the odometry
     * starts from it. If not, it starts from this alliance's default start pose.
     */
    protected void initializeTeleOpOdometry(Alliance teleOpAlliance) {
        startHiveLimelight(teleOpAlliance);
        teleOpOdometry = true;
    }

    private void addTeleOpStartPoseTelemetry() {
        AutoEndPose saved = autoEndPose;
        Pose2d start = teleOpStartPose();
        telemetry.addData("Start pose", "(%.1f, %.1f) at %.0f deg", start.position.x, start.position.y,
                Math.toDegrees(start.heading.toDouble()));
        if (saved == null) {
            telemetry.addData("Start pose from", "DEFAULT (no final pose from an auto)");
        } else {
            telemetry.addData("Start pose from", "END OF %s, saved %.0f s ago",
                    saved.autoName, (System.nanoTime() - saved.savedNanos) / 1e9);
        }
    }

    /** The auto's final pose if there is one, otherwise this alliance's default start pose. */
    private Pose2d teleOpStartPose() {
        AutoEndPose saved = autoEndPose;
        if (saved != null) {
            return saved.pose;
        }
        return alliance == Alliance.RED ? RED_TELEOP_DEFAULT_START : BLUE_TELEOP_DEFAULT_START;
    }

    /** TeleOp: call right after START. Sets the odometry to the start pose shown during INIT. */
    protected void startTeleOpOdometry() {
        teleOpPoseHold.reset();
        Pose2d start = teleOpStartPose();
        // Read the Pinpoint first, so the start pose applies from its current reading.
        drive.updatePoseEstimate();
        drive.localizer.setPose(start);
        // An auto's end pose is for one TeleOp only. A later TeleOp without a new auto uses the default.
        autoEndPose = null;
        aimAtAudienceCell = turretFieldX(start) >= 0.0;
    }

    protected void updateTeleOpDrive() {
        long nowNanos = System.nanoTime();
        // Road Runner uses forward, left strafe, and counterclockwise rotation as positive.
        double axial = finiteStickValue(-gamepad1.left_stick_y);
        double lateral = finiteStickValue(-gamepad1.left_stick_x);
        double turn = finiteStickValue(-gamepad1.right_stick_x);
        boolean gamepadAssigned = gamepad1.getGamepadId() != Gamepad.ID_UNASSOCIATED;
        boolean manualDrive = gamepadAssigned && (Math.hypot(axial, lateral) > DRIVE_STICK_DEADBAND
                || Math.abs(turn) > DRIVE_STICK_DEADBAND);
        if (manualDrive) {
            teleOpPoseHold.reset();
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(Math.pow(axial, 3), Math.pow(lateral, 3)), Math.pow(turn, 3)),
                    TELEOP_DRIVE_POWER_SCALE);
        } else if (!gamepadAssigned) {
            stopTeleOpDrive();
        } else if (!teleOpPoseHold.isSettling() && !teleOpPoseHold.isHolding()) {
            // Start braking as soon as the sticks go neutral, before reading Pinpoint.
            drive.setDrivePowers(TeleOpPoseHold.STOPPED);
        }

        try {
            PoseVelocity2d velocity = drive.updatePoseEstimate();
            updateOdometryResetButtons();
            if (isStopRequested()) {
                stopTeleOpDrive();
            } else if (gamepadAssigned && !manualDrive) {
                // Sticks neutral: hold the pose, or stop if Pinpoint is not ready.
                // (Manual driving and an unassigned gamepad already set the drive powers above.)
                if (drive.localizer instanceof PinpointLocalizer
                        && ((PinpointLocalizer) drive.localizer).driver.getDeviceStatus()
                        == GoBildaPinpointDriver.DeviceStatus.READY) {
                    PoseVelocity2d powers = teleOpPoseHold.update(nowNanos, drive.localizer.getPose(), velocity);
                    drive.setDrivePowers(powers, TELEOP_DRIVE_POWER_SCALE);
                } else {
                    stopTeleOpDrive();
                }
            }
        } catch (RuntimeException e) {
            if (!manualDrive) {
                stopTeleOpDrive();
            }
            throw e;
        }
    }

    protected void stopTeleOpDrive() {
        teleOpPoseHold.reset();
        drive.setDrivePowers(TeleOpPoseHold.STOPPED);
    }

    private static double finiteStickValue(double value) {
        return Double.isFinite(value) ? value : 0.0;
    }

    /**
     * TeleOp: call every loop, right after drive.updatePoseEstimate(). When G1 presses D-pad right or left,
     * the robot is on that reset spot, so the odometry is set to it (see RED_RESET_DPAD_RIGHT).
     */
    protected void updateOdometryResetButtons() {
        boolean right = gamepad1.dpad_right;
        boolean left = gamepad1.dpad_left;
        Pose2d reset = null;
        if (right && !resetDpadRightWasPressed) {
            reset = alliance == Alliance.RED ? RED_RESET_DPAD_RIGHT : BLUE_RESET_DPAD_RIGHT;
        } else if (left && !resetDpadLeftWasPressed) {
            reset = alliance == Alliance.RED ? RED_RESET_DPAD_LEFT : BLUE_RESET_DPAD_LEFT;
        }
        resetDpadRightWasPressed = right;
        resetDpadLeftWasPressed = left;

        if (reset != null) {
            drive.localizer.setPose(reset);
            teleOpPoseHold.reset();
            // The odometry is right again, and older camera positions no longer match it.
            resetAimCorrection();
            cameraHistory.clear();
        }
    }

    /**
     * Call every tracking loop with the latest drive.localizer.getPose(). Aims the
     * turret at this alliance's HIVE CELL on the robot's half of the field (audience half or far half), in the up
     * position whether the CELL is up or down right now: at the middle of its AprilTags, shifted
     * when the robot is off to the side (SIDE_AIM_IN). When the Limelight sees that CELL's
     * tags, it corrects the odometry's aim at their middle. During manual aiming (G2 B), or before the turret is
     * zeroed, the automatic aim is only displayed.
     */
    protected void updateTurretOdometryAim(Pose2d pose) {
        double heading = pose.heading.toDouble();
        double turretX = turretFieldX(pose);
        double turretY = pose.position.y + TURRET_FORWARD_OFFSET_IN * Math.sin(heading)
                + TURRET_LEFT_OFFSET_IN * Math.cos(heading);
        boolean audienceCell = aimAtAudienceCell;
        if (turretX > CELL_SWITCH_HYSTERESIS_IN) {
            audienceCell = true;
        } else if (turretX < -CELL_SWITCH_HYSTERESIS_IN) {
            audienceCell = false;
        }
        if (audienceCell != aimAtAudienceCell) {
            aimAtAudienceCell = audienceCell;
            // The other CELL gets its own correction from its own tags. The recorded odometry aims were at
            // the old CELL.
            resetAimCorrection();
            cameraHistory.clear();
        }

        // The middle of the aimed CELL's tags, in the up position.
        double cellX = aimAtAudienceCell ? UP_CELL_TAG_ROW_X : -UP_CELL_TAG_ROW_X;
        double cellY = alliance == Alliance.RED ? -HIVE_CELL_Y : HIVE_CELL_Y;
        double dx = cellX - turretX;
        double dy = cellY - turretY;
        odometryHiveDistanceMeters = DistanceUnit.INCH.toMeters(Math.hypot(dx, dy));
        // The cluster center's direction from the turret, counterclockwise from the robot's forward direction.
        double ccwDegrees = AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(dy, dx) - heading));
        double odometryAimDegrees = AngleUnit.normalizeDegrees(TURRET_DEGREES_PER_CCW_DEGREE * ccwDegrees);
        // The aim point, SIDE_AIM_IN deeper into the CELL (toward the HIVE's pivot at x = 0), and how much more the
        // turret turns to point at it than at the tags' middle: 0 straight in line with the CELL, more the farther
        // to the side.
        double sideAimIn = Double.isFinite(SIDE_AIM_IN) ? SIDE_AIM_IN : 0.0;
        double aimX = cellX + (aimAtAudienceCell ? -sideAimIn : sideAimIn);
        double aimY = cellY;
        double sideAimDegrees = ccwRadiansToTurretDegrees(AngleUnit.normalizeRadians(
                Math.atan2(aimY - turretY, aimX - turretX) - Math.atan2(dy, dx)));

        // The Limelight can measure the odometry's error whenever the turret angle is known, also during
        // manual aiming, so the correction is ready when odometry aiming comes back on.
        long nowNanos = System.nanoTime();
        if (turretZeroedAtMagnet) {
            updateAimCorrection(nowNanos, heading, turretX, turretY, odometryAimDegrees, cellX, cellY);
        } else {
            cameraHistory.clear();
        }
        double correction = appliedAimCorrection(nowNanos);
        // The correction compares the camera's view of the tags' middle with odometryAimDegrees, which leaves the
        // side aim out, so the correction cannot undo it.
        double aimDegrees = AngleUnit.normalizeDegrees(odometryAimDegrees + sideAimDegrees + correction);
        // Keep where the turret should point, before travel-limit clamping, also for manual aiming.
        turretAimDegrees = aimDegrees;

        aimingAtText = String.format("%s CELL, %.0f in away, side aim %.1f deg",
                aimAtAudienceCell ? "AUDIENCE" : "FAR", Math.hypot(dx, dy), Math.abs(sideAimDegrees));

        if (!turretAutoTracking || !turretZeroedAtMagnet) {
            return;
        }
        int targetTicks = turretTargetTicks(aimDegrees);
        if (!turretVelocityCommanded || targetTicks != commandedTurretTicks) {
            commandTurretPosition(targetTicks);
        }
    }

    /** Call after shooter.update() and turret aiming each TeleOp loop. */
    protected void updateShootReadyLight() {
        boolean speedReady = shooter.isConnected() && shooter.getTargetRpm() > 0.0
                && Math.abs(shooter.getRpm() - shooter.getTargetRpm()) <= SHOOT_READY_RPM_TOLERANCE;
        double aimError = turretAimErrorDegrees();
        boolean aimReady = Math.abs(aimError) <= SHOOT_READY_AIM_TOLERANCE_DEGREES;
        boolean ready = speedReady && aimReady;
        lightLeft.setPosition(ready ? INDICATOR_GREEN_POSITION : INDICATOR_RED_POSITION);
        telemetry.addData("Ready to shoot", ready ? "YES" : "NO");
        telemetry.addData("Turret aim error (deg)", "%.1f", aimError);
    }

    protected boolean isTurretOnTarget() {
        return Math.abs(turretAimErrorDegrees()) <= SHOOT_READY_AIM_TOLERANCE_DEGREES;
    }

    private double turretAimErrorDegrees() {
        return turretZeroedAtMagnet && Double.isFinite(turretAimDegrees)
                ? AngleUnit.normalizeDegrees(turretAimDegrees
                        - turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEGREE)
                : Double.NaN;
    }

    /** A counterclockwise angle in radians, as turret degrees (see TURRET_DEGREES_PER_CCW_DEGREE). */
    private static double ccwRadiansToTurretDegrees(double ccwRadians) {
        return TURRET_DEGREES_PER_CCW_DEGREE * Math.toDegrees(ccwRadians);
    }

    /**
     * Records where the turret and camera are now, then, for each new Limelight frame, measures how far off
     * the odometry aim is. From the aimed CELL's tags in the frame it finds the middle of the tags: halfway
     * between the middle 2 tags when both are in view; otherwise from whichever of the CELL's tags are in view
     * and their known spacing. That middle, seen from the turret's turning point at the moment the frame was
     * taken, is where the turret should have pointed; the difference from the odometry aim at that moment is
     * the correction. Only the aimed CELL's tags count. They only face the robot's half of the field while
     * that CELL is up.
     */
    private void updateAimCorrection(long nowNanos, double heading, double turretX, double turretY,
                                     double odometryAimDegrees, double middleX, double middleY) {
        double turretDegrees = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEGREE;
        double cameraDirection = heading + Math.toRadians(turretDegrees / TURRET_DEGREES_PER_CCW_DEGREE);
        cameraHistory.addLast(new CameraSample(nowNanos, turretDegrees, odometryAimDegrees,
                turretX + LIMELIGHT_FORWARD_OFFSET_IN * Math.cos(cameraDirection),
                turretY + LIMELIGHT_FORWARD_OFFSET_IN * Math.sin(cameraDirection), cameraDirection));
        while (nowNanos - cameraHistory.peekFirst().nanos > CAMERA_HISTORY_NS) {
            cameraHistory.pollFirst();
        }

        LLResult result = getFreshLimelightResult();
        if (result == null || !result.isValid()) {
            return;
        }
        // A new reading can still hold the same camera frame; use each frame once.
        double frameTimestamp = result.getTimestamp();
        if (!Double.isFinite(frameTimestamp) || frameTimestamp <= 0.0
                || frameTimestamp == lastCorrectionFrameTimestamp) {
            return;
        }
        lastCorrectionFrameTimestamp = frameTimestamp;
        // When the frame was taken: its age since it arrived plus the camera's own delay.
        double frameAgeMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        if (!Double.isFinite(frameAgeMs) || frameAgeMs < 0.0) {
            return;
        }
        CameraSample camera = cameraSampleAt(nowNanos - Math.round(frameAgeMs * 1_000_000.0));
        if (camera == null) {
            return;
        }

        // The aimed CELL's tags in view: each one's place in the row, and its angle from the center of the
        // camera's view in turret degrees.
        int firstTag = aimedCellFirstTag();
        boolean[] seen = new boolean[4];
        double[] rowOffsets = new double[4];
        double[] angles = new double[4];
        int count = 0;
        double middleAngleSum = 0.0;
        int middleCount = 0;
        for (FiducialResult tag : result.getFiducialResults()) {
            int index = tag.getFiducialId() - firstTag;
            // Use the camera's optical center even if the pipeline crosshair has been moved.
            double tx = tag.getTargetXDegreesNoCrosshair();
            if (index < 0 || index > 3 || seen[index] || !Double.isFinite(tx)) {
                continue;
            }
            seen[index] = true;
            double angle = LIMELIGHT_TX_TO_TURRET_DEGREES * tx;
            rowOffsets[count] = TAG_ROW_OFFSETS_IN[index];
            angles[count] = angle;
            count++;
            if (index == 1 || index == 2) {
                middleAngleSum += angle;
                middleCount++;
            }
        }
        if (count == 0) {
            return;
        }

        // The middle of the tags, as an angle from the center of the camera's view (turret degrees).
        double middleAngle;
        if (middleCount == 2) {
            // Both middle tags are in view: halfway between them.
            middleAngle = middleAngleSum / 2.0;
        } else if (count >= 2) {
            // Fit a line through the tags' angles against their places in the row, and read it at the middle.
            middleAngle = lineValueAtZero(rowOffsets, angles, count);
        } else {
            // One tag: add the angle between it and the middle, from the known layout.
            double rowDirection = aimAtAudienceCell ? 1.0 : -1.0;
            double tagY = middleY + rowDirection * rowOffsets[0];
            double tagToMiddleCcw = AngleUnit.normalizeRadians(Math.atan2(middleY - camera.y, middleX - camera.x)
                    - Math.atan2(tagY - camera.y, middleX - camera.x));
            middleAngle = angles[0] + TURRET_DEGREES_PER_CCW_DEGREE * Math.toDegrees(tagToMiddleCcw);
        }
        // The same middle seen from the turret's turning point, which is LIMELIGHT_FORWARD_OFFSET_IN behind the
        // camera. When the middle is in the center of the camera's view, both angles are zero.
        double distance = Math.hypot(middleX - camera.x, middleY - camera.y);
        double middleRadians = Math.toRadians(middleAngle);
        double fromTurretDegrees = Math.toDegrees(Math.atan2(distance * Math.sin(middleRadians),
                LIMELIGHT_FORWARD_OFFSET_IN + distance * Math.cos(middleRadians)));
        // Where the turret should have pointed at that moment, minus where odometry aimed it then.
        double sample = AngleUnit.normalizeDegrees(
                camera.turretDegrees + fromTurretDegrees - camera.odometryAimDegrees);
        if (!Double.isFinite(sample)) {
            return;
        }
        addAimCorrectionSample(nowNanos, sample);
    }

    /** The value at x = 0 of the straight line that best fits these points. */
    private static double lineValueAtZero(double[] x, double[] y, int count) {
        double meanX = 0.0;
        double meanY = 0.0;
        for (int i = 0; i < count; i++) {
            meanX += x[i];
            meanY += y[i];
        }
        meanX /= count;
        meanY /= count;
        double sumXX = 0.0;
        double sumXY = 0.0;
        for (int i = 0; i < count; i++) {
            sumXX += (x[i] - meanX) * (x[i] - meanX);
            sumXY += (x[i] - meanX) * (y[i] - meanY);
        }
        return sumXX > 0.0 ? meanY - sumXY / sumXX * meanX : meanY;
    }

    /** The first of the 4 tag IDs on the CELL the turret aims at. */
    private int aimedCellFirstTag() {
        return alliance == Alliance.RED
                ? (aimAtAudienceCell ? RED_AUDIENCE_CELL_FIRST_TAG : RED_FAR_CELL_FIRST_TAG)
                : (aimAtAudienceCell ? BLUE_AUDIENCE_CELL_FIRST_TAG : BLUE_FAR_CELL_FIRST_TAG);
    }

    /** The recorded turret and camera state at this time, between two samples. Null if not recorded. */
    private CameraSample cameraSampleAt(long nanos) {
        CameraSample before = null;
        for (CameraSample sample : cameraHistory) {
            if (sample.nanos <= nanos) {
                before = sample;
                continue;
            }
            if (before == null) {
                // Older than the recorded history.
                return null;
            }
            double fraction = (double) (nanos - before.nanos) / (sample.nanos - before.nanos);
            return new CameraSample(nanos,
                    before.turretDegrees + fraction * (sample.turretDegrees - before.turretDegrees),
                    before.odometryAimDegrees + fraction
                            * AngleUnit.normalizeDegrees(sample.odometryAimDegrees - before.odometryAimDegrees),
                    before.x + fraction * (sample.x - before.x),
                    before.y + fraction * (sample.y - before.y),
                    before.direction + fraction * AngleUnit.normalizeRadians(sample.direction - before.direction));
        }
        return before;
    }

    private void addAimCorrectionSample(long nowNanos, double sampleDegrees) {
        double stepSeconds;
        if (hasAimCorrection) {
            double sinceSeconds = (nowNanos - lastAimCorrectionNanos) / 1e9;
            if (sinceSeconds > AIM_CORRECTION_HOLD_S) {
                // Tags came back after the hold: carry on from what is applied now, partly or fully faded.
                aimCorrectionDegrees = appliedAimCorrection(nowNanos);
            }
            stepSeconds = Math.min(sinceSeconds, AIM_CORRECTION_MAX_STEP_S);
        } else {
            aimCorrectionDegrees = 0.0;
            stepSeconds = AIM_CORRECTION_MAX_STEP_S;
        }
        double blend = stepSeconds / (AIM_CORRECTION_SMOOTHING_S + stepSeconds);
        double change = AngleUnit.normalizeDegrees(sampleDegrees - aimCorrectionDegrees);
        aimCorrectionDegrees = AngleUnit.normalizeDegrees(aimCorrectionDegrees + blend * change);
        hasAimCorrection = true;
        lastAimCorrectionNanos = nowNanos;
    }

    /** The correction to add to the odometry aim now, fading once tags are gone. */
    private double appliedAimCorrection(long nowNanos) {
        if (!hasAimCorrection) {
            return 0.0;
        }
        double sinceSeconds = (nowNanos - lastAimCorrectionNanos) / 1e9;
        double fade = Range.clip(1.0 - (sinceSeconds - AIM_CORRECTION_HOLD_S) / AIM_CORRECTION_FADE_S, 0.0, 1.0);
        return aimCorrectionDegrees * fade;
    }

    private void resetAimCorrection() {
        hasAimCorrection = false;
        aimCorrectionDegrees = 0.0;
    }

    /** Field x of the turret's turning point, for this robot pose. */
    private static double turretFieldX(Pose2d pose) {
        double heading = pose.heading.toDouble();
        return pose.position.x + TURRET_FORWARD_OFFSET_IN * Math.cos(heading)
                - TURRET_LEFT_OFFSET_IN * Math.sin(heading);
    }

    /**
     * Encoder target for a turret angle in (-180, 180]. Within the travel limits there is only one way to point
     * there, except right behind the robot, where the turret keeps to the side it is on (see
     * TURRET_WRAP_HYSTERESIS_DEGREES).
     */
    private int turretTargetTicks(double aimDegrees) {
        double limitDegrees = TURRET_MAX_TARGET_TICKS / TURRET_TICKS_PER_DEGREE;
        double currentDegrees = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEGREE;
        // The same direction, counted the shortest way round from where the turret is now.
        double nearestDegrees = currentDegrees + AngleUnit.normalizeDegrees(aimDegrees - currentDegrees);
        double degrees = Math.abs(nearestDegrees) <= limitDegrees + TURRET_WRAP_HYSTERESIS_DEGREES
                ? nearestDegrees : aimDegrees;
        return boundTurretTarget(degrees * TURRET_TICKS_PER_DEGREE);
    }

    /** TeleOp: true enables automatic aiming; false hands control to updateTurretManualAim(). */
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
     * TeleOp manual aiming for a zeroed turret: the stick turns it no farther than the travel limits, and it
     * holds where it is when the stick is released. Does nothing while odometry aiming, or before the turret
     * is zeroed (updateTurretManualBackup() handles that case).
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
     * Call every tracking loop before the turret is aimed. Every time the turret passes the magnet switch slowly
     * (TURRET_REZERO_MAX_DEGREES_PER_SECOND), that spot becomes the new zero, so encoder drift cannot build up
     * during the match. A fast pass keeps the old zero. The 180 degree travel limits count from that zero.
     */
    protected void updateTurretMagnetRezero() {
        boolean pressed = turretLimitSwitch.isPressed();
        boolean justReachedMagnet = pressed && !turretSwitchWasPressed;
        turretSwitchWasPressed = pressed;
        if (justReachedMagnet && turretZeroedAtMagnet && !isTurretSlowEnoughToRezero()) {
            turretFastMagnetPasses++;
        } else if (justReachedMagnet && turretZeroedAtMagnet) {
            int oldTicks = turretMotor.getCurrentPosition();
            resetTurretEncoderAtMagnet();
            // Aiming sends the turret its target again on this same loop, measured from the new zero.
            turretVelocityCommanded = false;
            turretRezeroCount++;
            lastTurretRezeroDegrees = oldTicks / TURRET_TICKS_PER_DEGREE;
            // The Limelight correction had made up for the old zero being off by this much, so take that
            // back out. Camera positions recorded before the new zero no longer match it.
            aimCorrectionDegrees = AngleUnit.normalizeDegrees(aimCorrectionDegrees - lastTurretRezeroDegrees);
            cameraHistory.clear();
        }
        if (turretRezeroCount == 0) {
            telemetry.addData("Turret magnet re-zeros", "0, %d fast passes ignored",
                    turretFastMagnetPasses);
        } else {
            telemetry.addData("Turret magnet re-zeros", "%d (last was off by %.1f deg), %d fast passes ignored",
                    turretRezeroCount, lastTurretRezeroDegrees, turretFastMagnetPasses);
        }
    }

    private boolean isTurretSlowEnoughToRezero() {
        return Math.abs(turretMotor.getVelocity())
                <= TURRET_REZERO_MAX_DEGREES_PER_SECOND * TURRET_TICKS_PER_DEGREE;
    }

    private int boundTurretTarget(double requestedTicks) {
        return (int) Math.round(Range.clip(requestedTicks,
                -TURRET_MAX_TARGET_TICKS, TURRET_MAX_TARGET_TICKS));
    }

    private void commandTurretPosition(int targetTicks) {
        // The bounded position controls direction and limits travel between OpMode loops.
        turretVelocityCommanded = true;
        commandedTurretTicks = targetTicks;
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

    /** Stops the turret motor and the Limelight. Call from a finally block when the OpMode ends. */
    protected void stopTurretAndLimelight() {
        try {
            lightLeft.setPosition(INDICATOR_RED_POSITION);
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

    /** True for the 4 tags on the CELL the turret aims at (see updateTurretOdometryAim()). */
    protected boolean isAimedCellTag(int id) {
        int firstTag = aimedCellFirstTag();
        return id >= firstTag && id <= firstTag + 3;
    }

    /**
     * Reads the Limelight's distance to a hive tag for the shooter's auto speed. Call after updating the aim.
     * While the turret aims automatically, only the tags on the aimed
     * CELL count, so the distance belongs to the CELL being shot at. During manual aiming, or before the
     * turret is zeroed, any of this alliance's hive tags count. getHiveDistanceMeters() returns the result.
     */
    protected void updateHiveDistance() {
        addLimelightConnectionTelemetry();
        boolean aimedCellOnly = turretAutoTracking && turretZeroedAtMagnet;
        FiducialResult target = null;
        double targetDistance = Double.NaN;
        boolean tagSeen = false;
        LLResult result = getFreshLimelightResult();
        if (result != null && result.isValid()) {
            for (FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (!isHiveTag(id)) {
                    telemetry.addData("Warning: unexpected tag ID", id);
                    continue;
                }
                tagSeen = true;
                if (aimedCellOnly && !isAimedCellTag(id)) {
                    continue;
                }
                double distance = tagDistanceMeters(tag);
                if (!Double.isFinite(distance)) {
                    continue;
                }

                // Keep the same tag while it stays in view, so the distance does not jump between tags.
                // Otherwise pick the largest tag.
                if (target == null || id == distanceTagId
                        || (target.getFiducialId() != distanceTagId
                        && tag.getTargetArea() > target.getTargetArea())) {
                    target = tag;
                    targetDistance = distance;
                }
            }
        }

        // Where the turret aims (from updateTurretOdometryAim(), earlier in the loop) and whether a hive tag is
        // in view, on one line.
        if (aimingAtText == null) {
            telemetry.addData("Tag seen", tagSeen ? "Yes" : "No");
        } else {
            telemetry.addData("Aiming at", "%s, %s", aimingAtText, tagSeen ? "tag seen" : "no tag");
        }

        distanceTagId = target == null ? -1 : target.getFiducialId();
        hiveDistanceMeters = targetDistance;
        addTagDistanceTelemetry(hiveDistanceMeters);
    }

    /**
     * Camera-to-tag distance in meters to the hive tag picked on the last updateHiveDistance() call, or NaN
     * if no suitable hive tag was in view.
     */
    protected double getHiveDistanceMeters() {
        return hiveDistanceMeters;
    }

    /**
     * Odometry distance in meters, along the floor, from the turret to the middle of the aimed CELL's tags,
     * from the last updateTurretOdometryAim() call, or NaN before the first. It leaves out the tags' height,
     * so it is shorter than the camera distance, but it changes with it as the robot drives, which is what
     * DistanceShooterSpeed uses to spot bad camera readings.
     */
    protected double getOdometryHiveDistanceMeters() {
        return odometryHiveDistanceMeters;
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

    /** Whether the Limelight is plugged in and answering. Shown during INIT and while autos and TeleOp run. */
    private void addLimelightConnectionTelemetry() {
        if (!limelightRequested) {
            return;
        }
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT FOUND: no \"%s\" in the robot configuration", LIMELIGHT_NAME);
        } else if (limelight.getTimeSinceLastUpdate() <= LIMELIGHT_LOST_MS) {
            telemetry.addData("Limelight", "PLUGGED IN");
        } else {
            telemetry.addData("Limelight", "NOT PLUGGED IN (or still starting up)");
        }
    }

    private void addLimelightPipelineTelemetry() {
        if (!limelightRequested) {
            return;
        }
        addLimelightConnectionTelemetry();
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

    /**
     * The turret angle and odometry aim (turret degrees), and where the Limelight was on the field and which way
     * it pointed (radians, counterclockwise from +X), at one moment.
     */
    private static final class CameraSample {
        final long nanos;
        final double turretDegrees;
        final double odometryAimDegrees;
        final double x;
        final double y;
        final double direction;

        CameraSample(long nanos, double turretDegrees, double odometryAimDegrees, double x, double y,
                     double direction) {
            this.nanos = nanos;
            this.turretDegrees = turretDegrees;
            this.odometryAimDegrees = odometryAimDegrees;
            this.x = x;
            this.y = y;
            this.direction = direction;
        }
    }

    /** The odometry pose an auto ended at, kept for the next TeleOp. */
    private static final class AutoEndPose {
        final Pose2d pose;
        final String autoName;
        final long savedNanos;

        AutoEndPose(Pose2d pose, String autoName) {
            this.pose = pose;
            this.autoName = autoName;
            this.savedNanos = System.nanoTime();
        }
    }
}
