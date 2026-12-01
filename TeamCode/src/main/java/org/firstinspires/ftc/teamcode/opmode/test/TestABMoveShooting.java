package org.firstinspires.ftc.teamcode.opmode.test;

import android.util.Log;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.PIDConstants;
import org.firstinspires.ftc.teamcode.opmode.InitOpMode;
import org.firstinspires.ftc.teamcode.opmode.LimelightVision;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Driver-controlled shooter calibration. Limelight field pose is read only when G1 A is newly
 * pressed; each accepted snapshot assigns a nearby named tile and creates one pending trial.
 * Flywheel RPM is manually adjusted between shots and turret/shooting angles remain uncommanded.
 */
@Config
@TeleOp(name = "Test AB Move Shooting", group = "FTC10820 Test")
public class TestABMoveShooting extends InitOpMode {
    /** AprilTag pipeline configured for the Limelight field botpose. */
    public static int SELECTED_PIPELINE = 0;

    private static final String TAG = "ShotCalibration";
    private static final double INITIAL_SHOOTER_RPM = 2200.0;
    private static final double SHOOTER_RPM_STEP = 50.0;
    private static final double MIN_SHOOTER_RPM = 250.0;

    private static final class Trial {
        final int number;
        final String tile;
        final double xInches;
        final double yInches;
        final double headingDegrees;
        final double targetRpm;
        final double measuredRpm;
        final double shootingAngleDegrees;
        final double poseFrameTimestamp;
        String outcome = "PENDING";

        Trial(int number, String tile, LimelightVision.FieldPoseSnapshot pose,
              double targetRpm, double measuredRpm, double shootingAngleDegrees) {
            this.number = number;
            this.tile = tile;
            this.xInches = pose.xInches;
            this.yInches = pose.yInches;
            this.headingDegrees = pose.headingDegrees;
            this.targetRpm = targetRpm;
            this.measuredRpm = measuredRpm;
            this.shootingAngleDegrees = shootingAngleDegrees;
            this.poseFrameTimestamp = pose.frameTimestamp;
        }

        String record() {
            return String.format("trial=%d tile=%s pose=(%.1f, %.1f in, %.1f deg) "
                            + "target=%.0f RPM actual=%s RPM shootingAngle=%s outcome=%s frame=%s",
                    number, tile, xInches, yInches, headingDegrees, targetRpm,
                    Double.isFinite(measuredRpm) ? String.format("%.0f", measuredRpm) : "unavailable",
                    Double.isFinite(shootingAngleDegrees)
                            ? String.format("%.1f deg", shootingAngleDegrees) : "pending",
                    outcome, Double.isFinite(poseFrameTimestamp)
                            ? String.format("%.0f", poseFrameTimestamp) : "unavailable");
        }
    }

    private static final class RpmStats {
        int shots;
        int hits;
    }

    private final Map<String, List<Trial>> trialsByTile = new LinkedHashMap<>();
    private Trial pendingTrial;
    private int nextTrialNumber = 1;
    private double shooterRpm = INITIAL_SHOOTER_RPM;
    private boolean shooterRunning;
    private double lastCapturedFrameTimestamp = Double.NaN;
    private String captureStatus = "Press G1 A when positioned to capture pose and start a trial.";

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            /* Initialization configures the selected Limelight pipeline, drive and shooter hardware.
             * The camera's status poller may report pipeline status, but field-pose frames are not
             * requested here or in the driver loop; they are consumed only on the G1 A capture edge. */
            int pipeline = Math.max(PIPE_ANY_HIVE, Math.min(PIPE_BLUE_HIVE, SELECTED_PIPELINE));
            initialize(pipeline);
            for (TestShotCalibration.FieldPosition position : TestShotCalibration.POSITIONS) {
                trialsByTile.put(position.tile, new ArrayList<>());
            }
            if (shooterMotor != null) {
                shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            stopShotMechanisms();
            if (vision != null) {
                vision.startStatusPolling();
            }
            if (pipeline != SELECTED_PIPELINE) {
                captureStatus = String.format(Locale.US, "Invalid pipeline %d; using %d.",
                        SELECTED_PIPELINE, pipeline);
            }

            telemetry.addLine("Manual drive enabled. Position robot at a marked tile center.");
            telemetry.addLine("G1 A: capture fresh field pose + trial; G1 X: hit; G1 B: miss.");
            telemetry.addLine("G1 RB: shooter toggle; G2 D-pad: +/-50 RPM; hold G2 RB: feed.");
            telemetry.addLine("No turret angle is commanded. G1 A must be pressed once per capture.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) {
                return;
            }

            boolean previousShooterToggle = false;
            boolean previousDpadUp = false;
            boolean previousDpadDown = false;
            boolean previousCapture = false;
            boolean previousHit = false;
            boolean previousMiss = false;

            /* The loop preserves the team's cubic mecanum response and manual RPM workflow. Pose
             * reads are edge-triggered below, so a cached Limelight frame is never repeatedly used
             * to update robot localization or silently reassign a tile while the robot is moving. */
            while (opModeIsActive()) {
                double axial = cube(-gamepad1.left_stick_y);
                double lateral = cube(-gamepad1.left_stick_x);
                double yaw = cube(-gamepad1.right_stick_x);
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(axial, lateral), yaw));

                boolean shooterToggle = gamepad1.right_bumper;
                if (shooterToggle && !previousShooterToggle) {
                    shooterRunning = !shooterRunning;
                }
                previousShooterToggle = shooterToggle;

                boolean dpadUp = gamepad2.dpad_up;
                boolean dpadDown = gamepad2.dpad_down;
                if (dpadUp && !previousDpadUp) {
                    shooterRpm += SHOOTER_RPM_STEP;
                }
                if (dpadDown && !previousDpadDown) {
                    shooterRpm = Math.max(MIN_SHOOTER_RPM, shooterRpm - SHOOTER_RPM_STEP);
                }
                previousDpadUp = dpadUp;
                previousDpadDown = dpadDown;

                updateShooterAndFeeder();

                boolean capturePressed = gamepad1.a;
                if (capturePressed && !previousCapture) {
                    captureTrialAtCurrentPose();
                }
                previousCapture = capturePressed;

                boolean hitPressed = gamepad1.x;
                if (hitPressed && !previousHit) {
                    markPendingTrial("HIT");
                }
                previousHit = hitPressed;

                boolean missPressed = gamepad1.b;
                if (missPressed && !previousMiss) {
                    markPendingTrial("MISS");
                }
                previousMiss = missPressed;

                updateCalibrationTelemetry();
                sleep(20);
            }
        } finally {
            /* Stop camera polling and every actuator even if initialization or the driver loop
             * exits exceptionally. This mode never operates the turret; shutdown still zeros it. */
            if (vision != null) {
                vision.stop();
            }
            safeStopActuators();
        }
    }

    private static double cube(double value) {
        double cubed = value * value * value;
        return Double.isFinite(cubed) ? cubed : 0.0;
    }

    private void updateShooterAndFeeder() {
        if (shooterMotor != null) {
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotor.setVelocity(shooterRunning ? PIDConstants.rpmToTicks(shooterRpm) : 0.0);
            if (!shooterRunning) {
                shooterMotor.setPower(0.0);
            }
        }

        boolean feedRequested = gamepad2.right_bumper;
        boolean feeding = feedRequested && shooterRunning;
        if (intakeMotor != null) intakeMotor.setPower(feeding ? 1.0 : 0.0);
        if (transferMotor != null) transferMotor.setPower(feeding ? 1.0 : 0.0);
        if (stopperServo != null) {
            stopperServo.setPosition(feeding ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
        }
    }

    /**
     * G1 A requests exactly one Limelight result; stale, invalid, wrong-pipeline, tagless, duplicate,
     * or out-of-tolerance poses are rejected with a visible reason. The robot stays at its measured
     * field coordinates and heading—the nearest named tile is only the calibration group label.
     * A successful capture stores the current target RPM, optional encoder-derived RPM, and the
     * explicit unset-or-team-provided angle placeholder before waiting for a hit/miss marker.
     */
    private void captureTrialAtCurrentPose() {
        if (pendingTrial != null) {
            captureStatus = "Mark the pending trial HIT (G1 X) or MISS (G1 B) first.";
            return;
        }
        if (vision == null) {
            captureStatus = "Capture rejected: Limelight is unavailable.";
            return;
        }

        LimelightVision.FieldPoseSnapshot pose = vision.getFieldPoseSnapshot();
        if (!pose.valid) {
            captureStatus = "Capture rejected: " + pose.failureReason + ".";
            return;
        }
        if (Double.isFinite(lastCapturedFrameTimestamp)
                && Double.compare(lastCapturedFrameTimestamp, pose.frameTimestamp) == 0) {
            captureStatus = "Capture rejected: same Limelight frame already captured; wait for a new frame.";
            return;
        }

        TestShotCalibration.PositionMatch match =
                TestShotCalibration.nearestPosition(pose.xInches, pose.yInches);
        if (match == null) {
            captureStatus = String.format("Capture rejected: (%.1f, %.1f) in is outside %.1f in "
                            + "of every tile center.", pose.xInches, pose.yInches,
                    TestShotCalibration.POSITION_MATCH_TOLERANCE_INCHES);
            return;
        }

        double actualRpm = measuredShooterRpm();
        double angle = TestShotCalibration.shootingAngleDegrees(match.position.tile);
        Trial trial = new Trial(nextTrialNumber++, match.position.tile, pose,
                shooterRpm, actualRpm, angle);
        List<Trial> tileTrials = trialsByTile.get(trial.tile);
        if (tileTrials == null) {
            captureStatus = "Capture rejected: tile trial storage is unavailable.";
            return;
        }
        tileTrials.add(trial);
        pendingTrial = trial;
        lastCapturedFrameTimestamp = pose.frameTimestamp;
        captureStatus = String.format("Captured #%d at %s (%.1f in from center); mark HIT or MISS.",
                trial.number, trial.tile, match.distanceInches);
        Log.i(TAG, "CAPTURE " + trial.record());
    }

    /**
     * G1 X/B can only resolve the one trial captured through G1 A; a marker without that pending
     * snapshot is ignored and reported. Final records are emitted to Logcat with the tile label so
     * the operator can keep the session grouped by position when reviewing or exporting results.
     */
    private void markPendingTrial(String outcome) {
        if (pendingTrial == null) {
            captureStatus = "No pending trial; press G1 A and capture a valid tile pose first.";
            return;
        }
        pendingTrial.outcome = outcome;
        captureStatus = String.format("Trial #%d marked %s at %s.",
                pendingTrial.number, outcome, pendingTrial.tile);
        Log.i(TAG, "RESULT " + pendingTrial.record());
        pendingTrial = null;
    }

    private double measuredShooterRpm() {
        if (shooterMotor == null || !Double.isFinite(PIDConstants.TICKS_PER_REVOLUTION)
                || PIDConstants.TICKS_PER_REVOLUTION <= 0.0) {
            return Double.NaN;
        }
        double rpm = Math.abs(shooterMotor.getVelocity()) * 60.0
                / PIDConstants.TICKS_PER_REVOLUTION;
        return Double.isFinite(rpm) ? rpm : Double.NaN;
    }

    private void updateCalibrationTelemetry() {
        telemetry.clearAll();
        telemetry.addLine("Manual-drive shooter calibration | pose read only on G1 A edge");
        telemetry.addData("Capture / result", captureStatus);
        telemetry.addData("Pending trial", pendingTrial == null ? "None"
                : String.format("#%d at %s; mark X=HIT / B=MISS", pendingTrial.number, pendingTrial.tile));
        telemetry.addData("Shooter", shooterRunning ? "ON" : "OFF");
        telemetry.addData("Target RPM", "%.0f (D-pad +/- %.0f)", shooterRpm, SHOOTER_RPM_STEP);
        double measured = measuredShooterRpm();
        telemetry.addData("Encoder-derived actual RPM", Double.isFinite(measured)
                ? String.format("%.0f", measured) : "Unavailable");
        telemetry.addData("Feeder", gamepad2.right_bumper && shooterRunning ? "FEEDING"
                : gamepad2.right_bumper ? "Blocked until shooter is ON" : "Stopped");
        telemetry.addData("Tile match tolerance", "%.1f in", TestShotCalibration.POSITION_MATCH_TOLERANCE_INCHES);
        telemetry.addLine("Angles: teammate data pending; no turret motion or angle command.");
        if (vision != null) {
            vision.addTelemetry(telemetry);
        }

        /* Tile rows summarize only completed HIT/MISS trials. Recommendations intentionally remain
         * unavailable until at least two RPM settings each have repeated trials, preventing a lone
         * outcome from being presented as an optimum. Full captured records are also sent to Logcat. */
        for (TestShotCalibration.FieldPosition position : TestShotCalibration.POSITIONS) {
            List<Trial> tileTrials = trialsByTile.get(position.tile);
            int hits = 0;
            int misses = 0;
            int pending = 0;
            TreeMap<Double, RpmStats> byRpm = new TreeMap<>();
            if (tileTrials != null) {
                for (Trial trial : tileTrials) {
                    if ("PENDING".equals(trial.outcome)) {
                        pending++;
                        continue;
                    }
                    RpmStats stats = byRpm.get(trial.targetRpm);
                    if (stats == null) {
                        stats = new RpmStats();
                        byRpm.put(trial.targetRpm, stats);
                    }
                    stats.shots++;
                    if ("HIT".equals(trial.outcome)) {
                        hits++;
                        stats.hits++;
                    } else {
                        misses++;
                    }
                }
            }
            telemetry.addData(position.tile,
                    String.format("%d hit / %d miss / %d pending | %s", hits, misses, pending,
                            provisionalRecommendation(byRpm)));
        }
        telemetry.addLine("Session records are grouped by tile in Logcat tag ShotCalibration.");
        telemetry.update();
    }

    private String provisionalRecommendation(TreeMap<Double, RpmStats> byRpm) {
        if (byRpm.size() < 2) {
            return "Provisional RPM: collect repeated results at 2+ RPM settings";
        }
        for (RpmStats stats : byRpm.values()) {
            if (stats.shots < 2) {
                return "Provisional RPM: repeat each tested RPM (>=2 trials/settings)";
            }
        }

        double bestRate = -1.0;
        List<Double> leaders = new ArrayList<>();
        StringBuilder rates = new StringBuilder();
        for (Map.Entry<Double, RpmStats> entry : byRpm.entrySet()) {
            double rate = (double) entry.getValue().hits / entry.getValue().shots;
            if (rates.length() > 0) rates.append(", ");
            rates.append(String.format("%.0f RPM %.0f%% (%d/%d)", entry.getKey(), rate * 100.0,
                    entry.getValue().hits, entry.getValue().shots));
            if (rate > bestRate) {
                bestRate = rate;
                leaders.clear();
                leaders.add(entry.getKey());
            } else if (Double.compare(rate, bestRate) == 0) {
                leaders.add(entry.getKey());
            }
        }
        StringBuilder recommendation = new StringBuilder("Provisional leader: ");
        for (int i = 0; i < leaders.size(); i++) {
            if (i > 0) recommendation.append(" / ");
            recommendation.append(String.format("%.0f RPM", leaders.get(i)));
        }
        recommendation.append(" | ").append(rates);
        return recommendation.toString();
    }

    private void safeStopActuators() {
        if (drive != null) {
            drive.leftFront.setPower(0.0);
            drive.rightFront.setPower(0.0);
            drive.leftBack.setPower(0.0);
            drive.rightBack.setPower(0.0);
        }
        if (shooterMotor != null) {
            shooterMotor.setVelocity(0.0);
            shooterMotor.setPower(0.0);
        }
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (transferMotor != null) transferMotor.setPower(0.0);
        if (turretMotor != null) turretMotor.setPower(0.0);
        if (stopperServo != null) stopperServo.setPosition(STOPPER_CLOSED_POSITION);
    }

    private void stopShotMechanisms() {
        if (shooterMotor != null) {
            shooterMotor.setVelocity(0.0);
            shooterMotor.setPower(0.0);
        }
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (transferMotor != null) transferMotor.setPower(0.0);
        if (turretMotor != null) turretMotor.setPower(0.0);
        if (stopperServo != null) stopperServo.setPosition(STOPPER_CLOSED_POSITION);
    }
}
