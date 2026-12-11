package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.opmode.InitOpMode;

import java.util.Arrays;
import java.util.function.IntPredicate;

abstract class AllianceAutoOpMode extends InitOpMode {
    private static final double MAX_WHEEL_SPEED = 60.0; // inches per second
    private static final ProfileAccelConstraint DRIVE_ACCEL = new ProfileAccelConstraint(-40.0, 55.0);
    private static final PoseVelocity2d STOPPED = new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
    private static final double FEED_SECONDS = 3.0;
    // The watched tags must stay in view this long to count as seen.
    private static final double TAG_CONFIRM_SECONDS = 1.5;
    // A tag dropping out of view for less than this (a blurry frame) does not restart the count.
    private static final double TAG_DROPOUT_SECONDS = 0.25;
    private static final double MAX_FRAME_GAP_SECONDS = 0.2;
    private static final int PICKUP_CYCLES = 3;
    private static final double TURRET_RETURN_TIMEOUT_SECONDS = 2.0;
    protected static final double FLOWER_RAMP_UP = 0.5;
    protected static final double FLOWER_RAMP_DOWN = 0.0;

    protected enum HiveStatus {
        TAG_VISIBLE, TAG_MISSING, UNKNOWN
    }

    @Override
    public final void runOpMode() {
        initialize();
        try {
            drive.setDrivePowers(STOPPED);
            intakeMotor.setPower(0.0);
            initializeTurretTracking(hivePipeline());
            runAuto();
        } finally {
            try {
                drive.setDrivePowers(STOPPED);
                stopScoringMechanisms();
            } finally {
                stopTurretTracking();
                // TeleOp keeps this zero, even if the turret did not stop exactly on the magnet.
                saveTurretZeroForTeleOp();
            }
        }
    }

    protected abstract void runAuto();

    /** The Limelight pipeline for this alliance's hive tags: PIPE_RED_HIVE or PIPE_BLUE_HIVE. */
    protected abstract int hivePipeline();

    protected boolean waitForAutoStart(Pose2d startPose) {
        telemetry.addData("Start pose", "(%.0f, %.0f) at %.0f deg", startPose.position.x,
                startPose.position.y, Math.toDegrees(startPose.heading.toDouble())).setRetained(true);
        waitForTurretZeroAtMagnet();
        if (!opModeIsActive()) {
            return false;
        }
        if (!isTurretHomed() || shooterMotor == null) {
            telemetry.addLine(!isTurretHomed()
                    ? "Place the turret at the magnet during INIT, then restart the OpMode"
                    : "Configure shooterMotor before running this OpMode");
            telemetry.update();
            return false;
        }

        drive.updatePoseEstimate();
        drive.localizer.setPose(startPose);
        return true;
    }

    protected TrajectoryActionBuilder autoActionBuilder(Pose2d startPose) {
        return drive.actionBuilder(startPose, new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MAX_WHEEL_SPEED),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel))), DRIVE_ACCEL);
    }

    protected void runActions(Action action) {
        Actions.runBlocking(packet -> {
            // Every auto loop goes through here, so the shooter PIDF updates on every loop.
            shooter.update();
            return opModeIsActive() && action.run(packet);
        });
    }

    protected TrajectoryActionBuilder addPickupCycles(TrajectoryActionBuilder path, Vector2d pickup,
                                                    Vector2d otherEnd) {
        for (int i = 0; i < PICKUP_CYCLES; i++) {
            path = path.endTrajectory()
                    .strafeToConstantHeading(otherEnd)
                    .endTrajectory()
                    .strafeToConstantHeading(pickup);
        }
        return path;
    }

    protected TrajectoryActionBuilder addShot(TrajectoryActionBuilder path, boolean closeGateAfter) {
        return addShot(path, closeGateAfter, FEED_SECONDS);
    }

    protected TrajectoryActionBuilder addShot(TrajectoryActionBuilder path, boolean closeGateAfter,
                                             double feedSeconds) {
        return path.stopAndAdd(() -> {
                    setGateOpen(true);
                    transferMotor.setPower(1.0);
                    intakeMotor.setPower(1.0);
                })
                .waitSeconds(feedSeconds)
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    transferMotor.setPower(0.0);
                    if (closeGateAfter) {
                        setGateOpen(false);
                    }
                });
    }

    /**
     * Watches for up to durationSeconds and returns TAG_VISIBLE as soon as a matching tag has stayed in view
     * for TAG_CONFIRM_SECONDS. Otherwise returns TAG_MISSING if the camera was working but never confirmed
     * a tag, or UNKNOWN if there were no recent Limelight frames.
     */
    protected HiveStatus observeHive(double durationSeconds, IntPredicate matchesTag) {
        ElapsedTime timer = new ElapsedTime();
        double lastTimestamp = Double.NaN;
        double lastFrameSeconds = Double.NEGATIVE_INFINITY;
        double lastSeenSeconds = Double.NEGATIVE_INFINITY;
        double visibleSince = Double.NaN;
        while (opModeIsActive() && timer.seconds() < durationSeconds) {
            LLResult frame = getFreshLimelightResult();
            double now = timer.seconds();
            double timestamp = frame == null ? 0.0 : frame.getTimestamp();
            if (Double.isFinite(timestamp) && timestamp > 0.0 && timestamp != lastTimestamp) {
                if (hasMatchingTag(frame, matchesTag)) {
                    // Start counting again if the tag was out of view for more than a brief dropout.
                    if (Double.isNaN(visibleSince) || now - lastSeenSeconds > TAG_DROPOUT_SECONDS) {
                        visibleSince = now;
                    }
                    lastSeenSeconds = now;
                }
                lastTimestamp = timestamp;
                lastFrameSeconds = now;
            }
            boolean inView = now - lastSeenSeconds <= TAG_DROPOUT_SECONDS;
            double seenFor = inView ? lastSeenSeconds - visibleSince : 0.0;
            // Stop waiting as soon as the tag has stayed in view long enough.
            if (inView && seenFor >= TAG_CONFIRM_SECONDS) {
                return HiveStatus.TAG_VISIBLE;
            }

            telemetry.addData("Hive check", "%.1f of %.0f s", now, durationSeconds);
            if (now - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
                telemetry.addData("Watched tags", "no Limelight frames");
            } else if (inView) {
                telemetry.addData("Watched tags", "SEEN for %.1f of %.1f s", seenFor, TAG_CONFIRM_SECONDS);
            } else {
                telemetry.addData("Watched tags", "not in view");
            }
            telemetry.update();
            shooter.update();
            sleep(10);
        }

        if (!opModeIsActive() || timer.seconds() - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
            return HiveStatus.UNKNOWN;
        }
        return HiveStatus.TAG_MISSING;
    }

    protected double observeHiveHeight(double durationSeconds, IntPredicate matchesTag) {
        ElapsedTime timer = new ElapsedTime();
        double lastTimestamp = Double.NaN;
        double lastFrameSeconds = Double.NEGATIVE_INFINITY;
        double lastSeenSeconds = Double.NEGATIVE_INFINITY;
        double visibleSince = Double.NaN;
        while (opModeIsActive() && timer.seconds() < durationSeconds) {
            LLResult frame = getFreshLimelightResult();
            double now = timer.seconds();
            double timestamp = frame == null ? 0.0 : frame.getTimestamp();
            if (Double.isFinite(timestamp) && timestamp > 0.0 && timestamp != lastTimestamp) {
                if (hasMatchingTag(frame, matchesTag)) {
                    // Start counting again if the tag was out of view for more than a brief dropout.
                    if (Double.isNaN(visibleSince) || now - lastSeenSeconds > TAG_DROPOUT_SECONDS) {
                        visibleSince = now;
                    }
                    lastSeenSeconds = now;
                }
                lastTimestamp = timestamp;
                lastFrameSeconds = now;
            }
            boolean inView = now - lastSeenSeconds <= TAG_DROPOUT_SECONDS;
            double seenFor = inView ? lastSeenSeconds - visibleSince : 0.0;
            // Stop waiting as soon as the tag has stayed in view long enough.
            if (inView && seenFor >= TAG_CONFIRM_SECONDS) {
               double z =  frame.getBotpose_MT2().getPosition().z;
               return z;
            }

            telemetry.addData("Hive check", "%.1f of %.0f s", now, durationSeconds);
            if (now - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
                telemetry.addData("Watched tags", "no Limelight frames");
            } else if (inView) {
                telemetry.addData("Watched tags", "SEEN for %.1f of %.1f s", seenFor, TAG_CONFIRM_SECONDS);
            } else {
                telemetry.addData("Watched tags", "not in view");
            }
            telemetry.update();
            shooter.update();
            sleep(10);
        }

        if (!opModeIsActive() || timer.seconds() - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
            return -1;
        }
        return -1;
    }

    private static boolean hasMatchingTag(LLResult frame, IntPredicate matchesTag) {
        if (frame.isValid()) {
            for (FiducialResult tag : frame.getFiducialResults()) {
                if (matchesTag.test(tag.getFiducialId())) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Turns the turret back to its magnet and re-zeroes it there, so TeleOp starts zeroed.
     * Runs alongside a drive with afterTime(0.0, returnTurretToMagnet()).
     */
    protected Action returnTurretToMagnet() {
        return new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                    startTurretReturnToMagnet();
                }
                // Keep running until it is done, but never hold up the auto for long.
                return !updateTurretReturnToMagnet() && timer.seconds() < TURRET_RETURN_TIMEOUT_SECONDS;
            }
        };
    }

    protected void setGateOpen(boolean open) {
        stopperServo.setPosition(open ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
        lightRight.setPosition(open ? INDICATOR_GREEN_POSITION : INDICATOR_RED_POSITION);
    }

    protected void setShooterRpm(double rpm) {
        shooter.setTargetRpm(rpm);
    }

    protected void stopScoringMechanisms() {
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        shooter.stop();
        flowerRampServo.setPosition(FLOWER_RAMP_UP);
        setGateOpen(false);
    }
}
