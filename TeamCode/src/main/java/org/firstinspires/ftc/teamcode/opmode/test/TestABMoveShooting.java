package org.firstinspires.ftc.teamcode.opmode.test;

import android.util.Log;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.opmode.InitOpMode;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Manual shooter A/B trial workflow. A capture records the current fresh camera pose and RPM
 * selection; the driver later labels that one pending trial as a hit or miss. This OpMode never
 * calls the turret-tracking update and does not command, zero, or infer a turret angle.
 */
public abstract class TestABMoveShooting extends InitOpMode {
    private static final String TAG = "ShotCalibration";
    private static final double TILE_TOLERANCE_INCHES =
            TestShotCalibration.DEFAULT_TILE_TOLERANCE_INCHES;

    private static final class TrialRecord {
        final String tile;
        final double xInches;
        final double yInches;
        final double headingDegrees;
        final double frameTimestamp;
        final double targetRpm;
        final double measuredRpm;
        final double angleDegrees;
        final boolean hit;

        TrialRecord(String tile, double xInches, double yInches, double headingDegrees,
                    double frameTimestamp, double targetRpm, double measuredRpm,
                    double angleDegrees, boolean hit) {
            this.tile = tile;
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingDegrees = headingDegrees;
            this.frameTimestamp = frameTimestamp;
            this.targetRpm = targetRpm;
            this.measuredRpm = measuredRpm;
            this.angleDegrees = angleDegrees;
            this.hit = hit;
        }
    }

    private static final class PendingTrial {
        final TestShotCalibration.TileCenter tile;
        final FieldPoseSnapshot pose;
        final double targetRpm;
        final double measuredRpm;

        PendingTrial(TestShotCalibration.TileCenter tile, FieldPoseSnapshot pose,
                     double targetRpm, double measuredRpm) {
            this.tile = tile;
            this.pose = pose;
            this.targetRpm = targetRpm;
            this.measuredRpm = measuredRpm;
        }
    }

    @Override
    public void runOpMode() {
        initialize();
        try {
            initializeTurretTracking(PIPE_ANY_HIVE);
            runCalibrationControls();
        } finally {
            stopTurretTracking();
        }
    }

    /**
     * Initializes manual drivetrain and shooter controls, then captures camera data only on a
     * rising-edge G1-A press. The Limelight status poller is started by shared initialization,
     * but no pose is read and no turret tracking is run during ordinary driver-loop iterations.
     */
    private void runCalibrationControls() {
        if (shooterMotor != null) {
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        double selectedRpm = SHOOTER_START_RPM;
        boolean shooterRunning = false;
        boolean pendingCapture = false;
        boolean dpadUpWasPressed = false;
        boolean dpadDownWasPressed = false;
        boolean shooterToggleWasPressed = false;
        boolean captureWasPressed = false;
        boolean hitWasPressed = false;
        boolean missWasPressed = false;
        double lastSeenFrameTimestamp = Double.NaN;
        String lastCaptureStatus = "Press G1 A to capture a fresh pose";
        PendingTrial pending = null;
        Map<String, List<TrialRecord>> trialsByTile = new LinkedHashMap<>();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {
            try {
                // Keep the incoming TeleOp's cubic mecanum response and coordinate convention for
                // manual drive, but deliberately omit updateTurretTracking() from this calibration loop.
                double axial = Math.pow(-gamepad1.left_stick_y, 3);
                double lateral = Math.pow(-gamepad1.left_stick_x, 3);
                double yaw = Math.pow(-gamepad1.right_stick_x, 3);
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(
                        Double.isFinite(axial) ? axial : 0.0,
                        Double.isFinite(lateral) ? lateral : 0.0),
                        Double.isFinite(yaw) ? yaw : 0.0));

                // Controller 2 adjusts the manually selected flywheel setpoint in 50 RPM steps;
                // G1-right-bumper toggles the wheel and G2-right-bumper independently feeds balls.
                boolean upPressed = gamepad2.dpad_up;
                boolean downPressed = gamepad2.dpad_down;
                if (upPressed && !dpadUpWasPressed) {
                    selectedRpm += SHOOTER_RPM_STEP;
                }
                if (downPressed && !dpadDownWasPressed) {
                    selectedRpm = Math.max(SHOOTER_MIN_RPM, selectedRpm - SHOOTER_RPM_STEP);
                }
                dpadUpWasPressed = upPressed;
                dpadDownWasPressed = downPressed;

                boolean shooterTogglePressed = gamepad1.right_bumper;
                if (shooterTogglePressed && !shooterToggleWasPressed) {
                    shooterRunning = !shooterRunning;
                }
                shooterToggleWasPressed = shooterTogglePressed;
                if (shooterMotor != null) {
                    // The established gearing conversion is 56 motor encoder ticks per flywheel rev.
                    shooterMotor.setVelocity(shooterRunning ? selectedRpm * 56.0 / 60.0 : 0.0);
                }
                boolean feedPressed = gamepad2.right_bumper;
                transferMotor.setPower(feedPressed ? 1.0 : 0.0);

                // G1-A takes one on-demand snapshot. Valid frames are consumed once even when their
                // pose is outside the requested tile area, so repeated button presses cannot reuse it.
                boolean capturePressed = gamepad1.a;
                if (capturePressed && !captureWasPressed) {
                    if (pendingCapture) {
                        lastCaptureStatus = "Capture rejected: label the pending trial with G1 X/B first";
                    } else {
                        FieldPoseSnapshot pose = readFieldPoseSnapshot();
                        if (!pose.valid) {
                            lastCaptureStatus = "Capture rejected: " + pose.failureReason;
                        } else if (Double.compare(pose.frameTimestamp, lastSeenFrameTimestamp) == 0) {
                            lastCaptureStatus = "Capture rejected: duplicate Limelight frame";
                        } else {
                            lastSeenFrameTimestamp = pose.frameTimestamp;
                            TestShotCalibration.TileCenter tile = TestShotCalibration.nearestTile(
                                    pose.xInches, pose.yInches, TILE_TOLERANCE_INCHES);
                            if (tile == null) {
                                lastCaptureStatus = String.format(Locale.US,
                                        "Capture rejected: pose is outside %.1f in tile tolerance",
                                        TILE_TOLERANCE_INCHES);
                            } else {
                                double measuredRpm = shooterMotor == null
                                        ? Double.NaN : shooterMotor.getVelocity() * 60.0 / 56.0;
                                pending = new PendingTrial(tile, pose, selectedRpm, measuredRpm);
                                pendingCapture = true;
                                lastCaptureStatus = "Pending " + tile.label + ": mark hit (G1 X) or miss (G1 B)";
                            }
                        }
                    }
                }
                captureWasPressed = capturePressed;

                // A pending record is immutable pose/setpoint data. Only the explicit hit/miss
                // buttons complete it; no movement correction or automatic RPM sweep is applied.
                boolean hitPressed = gamepad1.x;
                boolean missPressed = gamepad1.b;
                if (pendingCapture && ((hitPressed && !hitWasPressed)
                        || (missPressed && !missWasPressed))) {
                    boolean hit = hitPressed && !hitWasPressed;
                    TrialRecord record = new TrialRecord(pending.tile.label,
                            pending.pose.xInches, pending.pose.yInches,
                            pending.pose.headingDegrees, pending.pose.frameTimestamp,
                            pending.targetRpm, pending.measuredRpm,
                            pending.tile.angleDegrees, hit);
                    List<TrialRecord> tileTrials = trialsByTile.get(record.tile);
                    if (tileTrials == null) {
                        tileTrials = new ArrayList<>();
                        trialsByTile.put(record.tile, tileTrials);
                    }
                    tileTrials.add(record);
                    Log.i(TAG, String.format(Locale.US,
                            "trial tile=%s result=%s pose=(%.2f, %.2f, %.2f deg) "
                                    + "targetRpm=%.0f measuredRpm=%s angleDeg=%s frame=%.3f",
                            record.tile, record.hit ? "HIT" : "MISS", record.xInches,
                            record.yInches, record.headingDegrees, record.targetRpm,
                            formatOptional(record.measuredRpm), formatOptional(record.angleDegrees),
                            record.frameTimestamp));
                    lastCaptureStatus = String.format(Locale.US,
                            "%s recorded at %.0f RPM", record.hit ? "HIT" : "MISS", record.targetRpm);
                    pending = null;
                    pendingCapture = false;
                }
                hitWasPressed = hitPressed;
                missWasPressed = missPressed;

                telemetry.clearAll();
                telemetry.addLine("Manual shooter calibration; no turret commands / no auto sweep");
                telemetry.addData("Drive", "G1 sticks; selected Limelight pipeline: AnyHive");
                telemetry.addData("Shooter", "%s | target %.0f flywheel RPM",
                        shooterRunning ? "ON" : "OFF", selectedRpm);
                telemetry.addData("Measured shooter RPM", shooterMotor == null ? "Unavailable"
                        : String.format(Locale.US, "%.0f", shooterMotor.getVelocity() * 60.0 / 56.0));
                telemetry.addData("Feed", feedPressed ? "On (G2 RB held)" : "Off");
                telemetry.addData("Capture", lastCaptureStatus);
                if (pendingCapture && pending != null) {
                    telemetry.addData("Pending pose", "%s (%.2f, %.2f) in, heading %.1f deg",
                            pending.tile.label, pending.pose.xInches, pending.pose.yInches,
                            pending.pose.headingDegrees);
                    telemetry.addData("Pending trial RPM", "target %.0f / measured %s",
                            pending.targetRpm, formatOptional(pending.measuredRpm));
                }
                telemetry.addData("Controls", "G1 A capture | X hit | B miss | RB shooter | G2 d-pad RPM | RB feed");
                addTrialSummaryTelemetry(trialsByTile);
                telemetry.update();
            } catch (Exception e) {
                handleExpection(e);
            }
        }

        // Leave all mechanisms stopped when this diagnostic OpMode exits.
        drive.leftFront.setPower(0.0);
        drive.rightFront.setPower(0.0);
        drive.leftBack.setPower(0.0);
        drive.rightBack.setPower(0.0);
        transferMotor.setPower(0.0);
        if (shooterMotor != null) {
            shooterMotor.setVelocity(0.0);
        }
    }

    /**
     * Shows counts by tile and only offers a clearly provisional RPM comparison when at least
     * two distinct setpoints each have repeated trials; small samples are not called an optimum.
     */
    private void addTrialSummaryTelemetry(Map<String, List<TrialRecord>> trialsByTile) {
        int totalTrials = 0;
        for (Map.Entry<String, List<TrialRecord>> entry : trialsByTile.entrySet()) {
            totalTrials += entry.getValue().size();
            telemetry.addData("Trials " + entry.getKey(), entry.getValue().size());
        }
        telemetry.addData("Recorded trials", totalTrials);
        Map<Integer, int[]> byRpm = new TreeMap<>();
        for (List<TrialRecord> tileTrials : trialsByTile.values()) {
            for (TrialRecord record : tileTrials) {
                int rpm = (int) Math.round(record.targetRpm);
                int[] counts = byRpm.get(rpm);
                if (counts == null) {
                    counts = new int[2];
                    byRpm.put(rpm, counts);
                }
                counts[0]++;
                if (record.hit) {
                    counts[1]++;
                }
            }
        }
        int repeatedSettings = 0;
        StringBuilder rates = new StringBuilder();
        for (Map.Entry<Integer, int[]> entry : byRpm.entrySet()) {
            int[] counts = entry.getValue();
            if (counts[0] >= 2) {
                repeatedSettings++;
            }
            if (rates.length() > 0) {
                rates.append(" | ");
            }
            rates.append(entry.getKey()).append(" RPM: ").append(counts[1]).append('/')
                    .append(counts[0]).append(" hits");
        }
        if (repeatedSettings >= 2) {
            telemetry.addData("Provisional comparison", rates.toString());
            telemetry.addLine("Exploratory only: repeated trials at 2+ settings are not a true optimum.");
        } else {
            telemetry.addData("RPM comparison", byRpm.isEmpty()
                    ? "No completed trials" : rates.toString());
            telemetry.addLine("Need 2+ trials at each of 2+ RPM settings for provisional comparison.");
        }
        telemetry.addLine("Tile angles: INSERT TEAM DATA HERE (all placeholders currently NaN)");
    }

    private static String formatOptional(double value) {
        return Double.isFinite(value) ? String.format(Locale.US, "%.1f", value) : "Unavailable / insert data";
    }
}
