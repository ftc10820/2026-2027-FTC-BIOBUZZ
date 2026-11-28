package org.firstinspires.ftc.teamcode.opmode.test;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.PIDConstants;
import org.firstinspires.ftc.teamcode.opmode.InitOpMode;
import org.firstinspires.ftc.teamcode.opmode.LimelightVision;
import org.firstinspires.ftc.teamcode.opmode.TrackingConfig;
import org.firstinspires.ftc.teamcode.opmode.TurretTracking;

/**
 * AprilTag range and Pinpoint pose test with an explicitly gated shot-test mode.
 *
 * Actuators are disabled by default. After enabling the Dashboard safety switch and confirming
 * encoder scales, G1 right bumper toggles the calibrated shooter/turret setpoints and G2 right
 * bumper feeds only while the target is fresh and both mechanisms are ready. This OpMode never
 * drives the chassis.
 */
@Config
@TeleOp(name = "Test AB Move Shooting", group = "FTC10820 Test")
public class TestABMoveShooting extends InitOpMode {
    /** 0 = any hive tag, 1 = red tag IDs, 2 = blue tag IDs (matches InitOpMode pipelines). */
    public static int SELECTED_PIPELINE = 0;

    // Record the current camera mounting for test logs. These values are not applied to the
    // camera-to-tag range; a field-relative transform also needs a known AprilTag field pose.
    public static double CAMERA_FORWARD_OFFSET_INCHES = 0.0;
    public static double CAMERA_LEFT_OFFSET_INCHES = 0.0;
    public static double CAMERA_HEIGHT_INCHES = 0.0;
    public static double CAMERA_YAW_OFFSET_DEGREES = 0.0;
    public static double CAMERA_PITCH_DEGREES = 0.0;

    /** Set to the robot's known starting pose in the team's Road Runner field frame. */
    public static double START_FIELD_X_INCHES = 0.0;
    public static double START_FIELD_Y_INCHES = 0.0;
    public static double START_HEADING_DEGREES = 0.0;

    /** Must be explicitly enabled in FTC Dashboard before any shooter/turret/feed output. */
    public static boolean ENABLE_ACTUATOR_TEST = false;

    /** Low RUN_TO_POSITION power fraction. Confirm the turret area is clear before enabling. */
    public static double TURRET_TEST_POWER = 0.15;

    /** Actual flywheel RPM must be within this band before feeding is allowed. */
    public static double SHOOTER_READY_TOLERANCE_RPM = 100.0;

    /** Turret encoder position must be within this many degrees before feeding. */
    public static double TURRET_READY_TOLERANCE_DEGREES = 2.0;

    /** The TeleOp search moves the turret in bounded 5-degree steps. */
    private static final double VISION_SEARCH_STEP_DEGREES = 5.0;

    private TurretTracking testTurret;
    private double visionSearchTargetDegrees = Double.NaN;
    private double visionSearchDirection = 1.0;

    /** Subclasses may opt into a bounded search when no fresh AprilTag is visible. */
    protected boolean searchWhenTargetMissing() {
        return false;
    }

    private static final class ShotSolution {
        final boolean valid;
        final double flywheelRpm;
        final double turretDegrees;

        ShotSolution(boolean valid, double flywheelRpm, double turretDegrees) {
            this.valid = valid;
            this.flywheelRpm = flywheelRpm;
            this.turretDegrees = turretDegrees;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        boolean hardwareReady = false;
        try {
            int pipeline = Math.max(PIPE_ANY_HIVE, Math.min(PIPE_BLUE_HIVE, SELECTED_PIPELINE));
            initialize(pipeline);
            hardwareReady = true;
            drive.localizer.setPose(new Pose2d(START_FIELD_X_INCHES, START_FIELD_Y_INCHES,
                    Math.toRadians(START_HEADING_DEGREES)));
            if (pipeline != SELECTED_PIPELINE) {
                telemetry.addData("Pipeline warning", "Invalid %d; using %d", SELECTED_PIPELINE, pipeline);
            }

            // This controller captures the turret encoder position at INIT as the zero angle.
            prepareTurretForTest();
            stopShotMechanisms();
            vision.startStatusPolling();

            telemetry.addLine("CHASSIS DRIVE DISABLED. Actuator test is OFF by default.");
            telemetry.addLine("Secure robot; confirm encoder scales, then enable ENABLE_ACTUATOR_TEST in Dashboard.");
            telemetry.addLine("G1 right bumper: toggle shooter/turret. G2 right bumper: feed only when ready.");
            telemetry.addLine("Keep the robot still while Pinpoint initializes in INIT.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            boolean shooterRequested = false;
            boolean previousToggleButton = false;
            while (opModeIsActive()) {
                // Keep odometry current whether or not an AprilTag is visible.
                drive.updatePoseEstimate();
                vision.update();

                Pose2d pose = drive.localizer.getPose();
                LimelightVision.TargetReading target = vision.getTargetReading();
                if (!ENABLE_ACTUATOR_TEST) {
                    shooterRequested = false;
                }
                boolean toggleButton = ENABLE_ACTUATOR_TEST && gamepad1.right_bumper;
                if (toggleButton && !previousToggleButton) {
                    shooterRequested = !shooterRequested;
                }
                previousToggleButton = toggleButton;

                ShotSolution solution = calculateShot(target);
                boolean shotReady = ENABLE_ACTUATOR_TEST && shooterRequested
                        && solution.valid
                        && TestShotCalibration.TICKS_PER_FLYWHEEL_REV_CONFIRMED
                        && TestShotCalibration.TURRET_ENCODER_SCALE_CONFIRMED
                        && shooterMotor != null;
                boolean turretAtTarget = false;
                boolean shooterAtSpeed = false;
                boolean searchingForTarget = false;
                if (shotReady) {
                    turretAtTarget = commandTurret(solution.turretDegrees);
                    shooterAtSpeed = commandShooter(solution.flywheelRpm);
                } else if (ENABLE_ACTUATOR_TEST && shooterRequested
                        && searchWhenTargetMissing() && !target.valid) {
                    // Search only the turret; shooter and feeder remain stopped without a fresh tag.
                    setFeedPower(false);
                    stopShooter();
                    searchingForTarget = commandVisionSearch();
                } else {
                    stopShotMechanisms();
                }

                boolean feedRequested = ENABLE_ACTUATOR_TEST && gamepad2.right_bumper;
                boolean feeding = feedRequested && shooterRequested && shotReady
                        && turretAtTarget && shooterAtSpeed;
                setFeedPower(feeding);
                updateTestTelemetry(pose, target, solution, shooterRequested,
                        turretAtTarget, shooterAtSpeed, feeding, searchingForTarget);
                sleep(20);
            }
        } finally {
            // Stop camera/background polling and leave every mechanism in a safe state.
            if (vision != null) {
                vision.stop();
            }
            safeStopActuators(hardwareReady);
        }
    }

    private void prepareTurretForTest() {
        if (turretMotor != null) {
            testTurret = new TurretTracking(turretMotor);
        }
    }

    private ShotSolution calculateShot(LimelightVision.TargetReading target) {
        if (target == null || !target.valid) {
            return new ShotSolution(false, Double.NaN, Double.NaN);
        }
        double rpm = TestShotCalibration.rpmForDistance(target.cameraRangeMeters);
        double turretDegrees = TestShotCalibration.turretDegreesForDistance(target.cameraRangeMeters);
        return new ShotSolution(Double.isFinite(rpm) && rpm > 0.0
                && Double.isFinite(turretDegrees), rpm, turretDegrees);
    }

    private boolean commandTurret(double targetDegrees) {
        if (testTurret == null || !TestShotCalibration.TURRET_ENCODER_SCALE_CONFIRMED) {
            return false;
        }
        if (!testTurret.commandTestAngle(targetDegrees, TURRET_TEST_POWER)) {
            return false;
        }
        return testTurret.isAtTestTarget(TURRET_READY_TOLERANCE_DEGREES);
    }

    private boolean commandVisionSearch() {
        if (testTurret == null || !TestShotCalibration.TURRET_ENCODER_SCALE_CONFIRMED
                || !Double.isFinite(TrackingConfig.SAFE_MIN_DEG)
                || !Double.isFinite(TrackingConfig.SAFE_MAX_DEG)
                || TrackingConfig.SAFE_MIN_DEG >= TrackingConfig.SAFE_MAX_DEG) {
            if (testTurret != null) testTurret.stop();
            return false;
        }

        if (!Double.isFinite(visionSearchTargetDegrees)) {
            double currentAngle = testTurret.getTestAngleDegrees();
            if (!Double.isFinite(currentAngle)) {
                testTurret.stop();
                return false;
            }
            visionSearchTargetDegrees = Math.max(TrackingConfig.SAFE_MIN_DEG,
                    Math.min(TrackingConfig.SAFE_MAX_DEG, currentAngle));
            visionSearchDirection = 1.0;
        }

        if (testTurret.isAtTestTarget(TURRET_READY_TOLERANCE_DEGREES)) {
            double nextAngle = visionSearchTargetDegrees
                    + visionSearchDirection * VISION_SEARCH_STEP_DEGREES;
            if (nextAngle > TrackingConfig.SAFE_MAX_DEG) {
                visionSearchDirection = -1.0;
                nextAngle = visionSearchTargetDegrees - VISION_SEARCH_STEP_DEGREES;
            } else if (nextAngle < TrackingConfig.SAFE_MIN_DEG) {
                visionSearchDirection = 1.0;
                nextAngle = visionSearchTargetDegrees + VISION_SEARCH_STEP_DEGREES;
            }
            visionSearchTargetDegrees = Math.max(TrackingConfig.SAFE_MIN_DEG,
                    Math.min(TrackingConfig.SAFE_MAX_DEG, nextAngle));
        }
        return testTurret.commandTestAngle(visionSearchTargetDegrees, TURRET_TEST_POWER);
    }

    private void stopShooter() {
        if (shooterMotor != null) {
            shooterMotor.setVelocity(0.0);
            shooterMotor.setPower(0.0);
        }
    }

    private boolean commandShooter(double targetFlywheelRpm) {
        if (shooterMotor == null || !TestShotCalibration.TICKS_PER_FLYWHEEL_REV_CONFIRMED
                || !Double.isFinite(targetFlywheelRpm) || targetFlywheelRpm <= 0.0) {
            return false;
        }
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setVelocity(PIDConstants.rpmToTicks(targetFlywheelRpm));

        double measuredFlywheelRpm = Math.abs(shooterMotor.getVelocity())
                * 60.0 / PIDConstants.TICKS_PER_REVOLUTION;
        return Math.abs(measuredFlywheelRpm - targetFlywheelRpm)
                <= SHOOTER_READY_TOLERANCE_RPM;
    }

    private void setFeedPower(boolean feeding) {
        if (intakeMotor != null) {
            intakeMotor.setPower(feeding ? 1.0 : 0.0);
        }
        if (transferMotor != null) {
            transferMotor.setPower(feeding ? 1.0 : 0.0);
        }
        if (stopperServo != null) {
            stopperServo.setPosition(feeding ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
        }
    }

    private void stopShotMechanisms() {
        setFeedPower(false);
        stopShooter();
        if (testTurret != null) {
            testTurret.stop();
        }
    }

    private void updateTestTelemetry(Pose2d robotPose, LimelightVision.TargetReading target,
                                     ShotSolution solution, boolean shooterRequested,
                                     boolean turretAtTarget, boolean shooterAtSpeed, boolean feeding,
                                     boolean searchingForTarget) {
        telemetry.clearAll();
        telemetry.addLine("CHASSIS DRIVE DISABLED — test shot outputs are gated");
        telemetry.addData("Actuator test enabled", ENABLE_ACTUATOR_TEST);
        telemetry.addData("Shot requested", shooterRequested);
        telemetry.addData("Feed", feeding ? "FEEDING" : "Stopped (hold G2 right bumper when ready)");
        telemetry.addData("Vision search", searchingForTarget ? "Scanning in 5-degree steps"
                : searchWhenTargetMissing() && shooterRequested && !target.valid
                ? "Unavailable — verify turret calibration and safe travel" : "Inactive");
        vision.addTelemetry(telemetry);
        telemetry.addData("Pose source", "GoBilda Pinpoint via Road Runner");
        telemetry.addData("Configured start x / y", "%.1f / %.1f in",
                START_FIELD_X_INCHES, START_FIELD_Y_INCHES);
        telemetry.addData("Configured start heading", "%.1f deg", START_HEADING_DEGREES);
        telemetry.addData("Camera mount XYZ (in)", "%.1f / %.1f / %.1f",
                CAMERA_FORWARD_OFFSET_INCHES, CAMERA_LEFT_OFFSET_INCHES, CAMERA_HEIGHT_INCHES);
        telemetry.addData("Camera mount yaw / pitch", "%.1f / %.1f deg",
                CAMERA_YAW_OFFSET_DEGREES, CAMERA_PITCH_DEGREES);
        telemetry.addData("Robot x / y", "%.1f / %.1f in",
                robotPose.position.x, robotPose.position.y);
        telemetry.addData("Robot heading", "%.1f deg",
                Math.toDegrees(robotPose.heading.toDouble()));

        if (target != null && target.valid) {
            telemetry.addData("Accepted tag ID", target.fiducialId);
            telemetry.addData("Camera-to-tag range", "%.3f m (%.1f in)",
                    target.cameraRangeMeters, target.cameraRangeMeters * 39.37007874);
            telemetry.addData("Frame timestamp", "%.3f", target.frameTimestamp);
        }

        if (solution.valid) {
            telemetry.addData("Calibrated flywheel target", "%.0f RPM", solution.flywheelRpm);
            telemetry.addData("Calibrated turret target", "%.1f deg from INIT encoder zero",
                    solution.turretDegrees);
        } else {
            telemetry.addLine("No shot setpoint: fresh tag/range must be inside the calibration table.");
        }
        telemetry.addData("Encoder ratio confirmed", TestShotCalibration.TICKS_PER_FLYWHEEL_REV_CONFIRMED);
        telemetry.addData("Turret scale confirmed", TestShotCalibration.TURRET_ENCODER_SCALE_CONFIRMED);
        telemetry.addData("Turret reached target", turretAtTarget);
        telemetry.addData("Shooter at speed", shooterAtSpeed);
        if (shooterMotor != null && TestShotCalibration.TICKS_PER_FLYWHEEL_REV_CONFIRMED) {
            double measuredRpm = Math.abs(shooterMotor.getVelocity())
                    * 60.0 / PIDConstants.TICKS_PER_REVOLUTION;
            telemetry.addData("Measured flywheel RPM", "%.0f", measuredRpm);
        } else if (shooterMotor != null) {
            telemetry.addData("Shooter encoder", "%.1f ticks/s (RPM conversion unconfirmed)",
                    shooterMotor.getVelocity());
        } else {
            telemetry.addLine("Shooter motor unavailable in hardware configuration.");
        }
        if (testTurret != null) {
            telemetry.addData("Turret encoder angle", "%.1f deg from INIT zero",
                    testTurret.getTestAngleDegrees());
        }
        telemetry.addLine("Tag range is camera-to-tag range, not a field-map distance.");
        telemetry.update();
    }

    private void safeStopActuators(boolean hardwareReady) {
        if (!hardwareReady) {
            return;
        }
        stopShotMechanisms();
        if (drive != null) {
            drive.leftFront.setPower(0.0);
            drive.rightFront.setPower(0.0);
            drive.leftBack.setPower(0.0);
            drive.rightBack.setPower(0.0);
        }
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
        if (stopperServo != null) {
            stopperServo.setPosition(STOPPER_CLOSED_POSITION);
        }
    }
}
