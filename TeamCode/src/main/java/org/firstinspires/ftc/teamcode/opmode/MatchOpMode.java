package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Shared lifecycle for match teleops and the alliance/starting-side autonomous entries.
 *
 * Drive and operator controls are left to the concrete teleop classes. No autonomous route or
 * turret calibration is present in this checkout, so the autonomous entry waits safely rather
 * than inventing a path, and turret tracking is explicitly disabled until calibration is verified.
 */
public abstract class MatchOpMode extends InitOpMode {
    private static final long TELEMETRY_INTERVAL_NS = 100_000_000L;

    protected TrackingConfig.Alliance matchAlliance;
    protected TrackingConfig.StartingSide matchStartingSide;
    protected TurretTracking turretTracking;
    private long lastTelemetryNanos;

    protected void initializeMatch(TrackingConfig.Alliance alliance,
                                   TrackingConfig.StartingSide startingSide,
                                   boolean autonomous) {
        matchAlliance = alliance == null ? TrackingConfig.Alliance.BLUE : alliance;
        matchStartingSide = startingSide == null
                ? TrackingConfig.StartingSide.GARDEN : startingSide;
        int pipeline = matchAlliance == TrackingConfig.Alliance.RED
                ? PIPE_RED_HIVE : PIPE_BLUE_HIVE;
        // Teleop callers pass false; autonomous callers use true to preserve match-frame Pinpoint state.
        initialize(pipeline, new Pose2d(0, 0, 0), autonomous);
        turretTracking = new TurretTracking(turretMotor);
        turretTracking.enabled = false;
        if (vision != null) vision.startStatusPolling();
        telemetry.addData("Match", "%s / %s", matchAlliance, matchStartingSide);
        telemetry.addLine(autonomous
                ? "No verified autonomous path in this checkout; drive outputs will remain stopped."
                : "Turret motion disabled: physical encoder scale and safe travel are unverified.");
        telemetry.update();
    }

    /**
     * Conservative autonomous fallback. It preserves the Driver Station entry and lifecycle,
     * but does not move the robot without a reviewed route and field-start calibration.
     */
    protected final void runPoseAuto(TrackingConfig.Alliance alliance,
                                     TrackingConfig.StartingSide startingSide) {
        try {
            initializeMatch(alliance, startingSide, true);
            waitForStart();
            while (opModeIsActive()) {
                if (drive != null) {
                    drive.leftFront.setPower(0.0);
                    drive.rightFront.setPower(0.0);
                    drive.leftBack.setPower(0.0);
                    drive.rightBack.setPower(0.0);
                }
                telemetry.addData("Autonomous", "Safe hold — route not configured");
                telemetry.update();
                idle();
            }
        } finally {
            finishMatch();
        }
    }

    /** Update only sensing; turret output remains disabled pending safe mechanical calibration. */
    protected final void updateTurretTracking() {
        if (drive != null) drive.updatePoseEstimate();
        if (vision != null) vision.update();
        if (turretTracking != null) turretTracking.stop();
    }

    protected final void addTurretTelemetry() {
        if (turretTracking == null) {
            telemetry.addLine("Turret tracking unavailable");
            return;
        }
        turretTracking.sample();
        telemetry.addData("Turret control", "DISABLED — calibration not verified");
        telemetry.addData("Turret encoder ticks", turretMotor == null
                ? "Unavailable" : turretMotor.getCurrentPosition());
        telemetry.addData("Turret fault", turretTracking.fault.isEmpty()
                ? "None" : turretTracking.fault);
        if (vision != null) vision.addTelemetry(telemetry);
    }

    protected final boolean telemetryDue() {
        long now = System.nanoTime();
        if (now - lastTelemetryNanos < TELEMETRY_INTERVAL_NS) return false;
        lastTelemetryNanos = now;
        return true;
    }

    protected final void finishMatch() {
        if (vision != null) vision.stop();
        if (turretTracking != null) turretTracking.stop();
        if (drive != null) {
            drive.leftFront.setPower(0.0);
            drive.rightFront.setPower(0.0);
            drive.leftBack.setPower(0.0);
            drive.rightBack.setPower(0.0);
        }
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (transferMotor != null) transferMotor.setPower(0.0);
        if (shooterMotor != null) {
            shooterMotor.setVelocity(0.0);
            shooterMotor.setPower(0.0);
        }
        if (turretMotor != null) turretMotor.setPower(0.0);
        if (stopperServo != null) stopperServo.setPosition(STOPPER_CLOSED_POSITION);
    }
}
